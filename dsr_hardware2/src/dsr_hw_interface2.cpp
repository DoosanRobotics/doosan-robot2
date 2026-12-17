/*********************************************************************
 * 
 * dsr_hardware2
 * Copyright (c) 2025 Doosan Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 *********************************************************************/
#include <boost/thread/thread.hpp>
#include <boost/assign/list_of.hpp>
#include <boost/bind.hpp>
#include <sstream>
#include <string>
#include <vector>
#include <thread>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <unistd.h>     
#include <math.h>

#include "dsr_hardware2/dsr_hw_interface2.h"
#include "dsr_hardware2/util.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "../../dsr_common2/include/DRFLEx.h"

using namespace std;
using namespace chrono;
using namespace DRAFramework;

bool g_bIsEmulatorMode = FALSE;
std::string g_model;
int m_nVersionDRCF;
constexpr size_t g_k_default_num_joint = 6;
constexpr size_t g_k_p3020_num_joint = 5;
constexpr size_t g_k_p3020_fixed_joint_index = 3;
// Controller generations that changed where the RT stream is reachable.
constexpr int g_k_drcf_v3   = 3000000;   // 3.0.0: rt_host starts being used
constexpr int g_k_drcf_v3_4 = 3040000;   // 3.4.0: RT is reachable on the robot IP
constexpr const char* g_k_legacy_rt_ip = "192.168.137.50";
// The ros2_control xacro files default rt_host to this, and it is a wildcard
// bind address, never somewhere the RT stream can be dialled. Treat it as unset.
constexpr const char* g_k_unset_rt_ip = "0.0.0.0";
// write() accepts a cycle only when its period lands inside this window around
// the nominal control period.
constexpr double g_k_dt_window_lo = 0.3;
constexpr double g_k_dt_window_hi = 1.5;
// How long one RT sample may be repeated before it counts as a stall, at the
// 100 Hz default rate. Scaled up for slower loops where one period is longer.
constexpr double g_k_rt_stale_timeout_s = 0.1;

// Parses a whole decimal integer, so "1.5", "2x" and "" are rejected.
static bool parse_whole_int(const std::string& text, int& value)
{
    if (text.empty()) return false;
    try {
        size_t used = 0;
        const int parsed = std::stoi(text, &used);
        if (used != text.size()) return false;
        value = parsed;
        return true;
    } catch (const std::exception &) {
        return false;
    }
}

// The rt_thread_policy and rt_thread_priority pairs DRFL accepts on Linux.
static bool rt_thread_sched_in_range(int policy, int priority)
{
    if (policy == -1) return true;                                    // restore the default
    if (policy == 0) return priority == 0;                            // SCHED_OTHER
    if (policy == 1 || policy == 2) return priority >= 1 && priority <= 99;  // SCHED_FIFO, SCHED_RR
    return false;
}

std::map<std::string, CDRFLEx*> g_drfl_instances;
std::mutex g_drfl_map_mutex;
CDRFLEx* g_active_drfl = nullptr;

void* get_drfl(const char* robot_name = nullptr){
    std::lock_guard<std::mutex> lock(g_drfl_map_mutex);

    if (robot_name == nullptr || strlen(robot_name) == 0) {
        if (!g_drfl_instances.empty()) {
            return g_drfl_instances.begin()->second;
        }
        return g_active_drfl;
    }

    auto it = g_drfl_instances.find(robot_name);
    if (it != g_drfl_instances.end()) {
        return it->second;
    }

    return g_active_drfl;
}

namespace dsr_hardware2{

CallbackReturn DRHWInterface::on_init(const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
    {
        return CallbackReturn::ERROR;
    }

    for(auto parameter : info.hardware_parameters) {
        if("host" == parameter.first) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "host : %s", parameter.second.c_str());
            drcf_ip_ = parameter.second;
        } else if("rt_host" == parameter.first) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "rt_host : %s", parameter.second.c_str());
            drcf_rt_ip_ = parameter.second;
        } else if("rt_thread_policy" == parameter.first) {
            rt_thread_policy_ = parameter.second;
        } else if("rt_thread_priority" == parameter.first) {
            rt_thread_priority_ = parameter.second;
        } else if("port" == parameter.first) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "port : %s", parameter.second.c_str());
            drcf_port_ = std::stoi(parameter.second);
        } else if("mode" == parameter.first) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "mode : %s", parameter.second.c_str());
            mode_ = parameter.second;
        } else if("model" == parameter.first) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "model : %s", parameter.second.c_str());
            model_ = parameter.second;
            std::transform(model_.begin(), model_.end(), model_.begin(), ::tolower);
            g_model = model_;
        } else if ("update_rate" == parameter.first) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"update_rate : %s", parameter.second.c_str());
            update_rate_ = std::stoi(parameter.second);
        } else {
            RCLCPP_WARN(rclcpp::get_logger("dsr_hw_interface2"), "Unexpected Parameter....\
                 key : %s, value : %s",parameter.first.c_str(), parameter.second.c_str());
        }
    }
    if(mode_ != "real" && mode_ != "virtual") {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                "[on_init] Invalid 'mode' : '%s'. Use mode:=real or mode:=virtual.", mode_.c_str());
        return CallbackReturn::ERROR;
    }
    // DRFL stores the RT thread scheduling here and applies it when connect_rt_control starts the RT
    // threads, so a value it refuses fails before the driver takes control authority or changes the robot mode.
    if (!rt_thread_policy_.empty() || !rt_thread_priority_.empty()) {
        int policy = -1;
        int priority = 0;
        if (rt_thread_policy_.empty()) {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                    "[RT] rt_thread_priority '%s' is set without rt_thread_policy. Set rt_thread_policy to "
                    "1 (SCHED_FIFO), 2 (SCHED_RR) or 0 (SCHED_OTHER).", rt_thread_priority_.c_str());
            return CallbackReturn::ERROR;
        }
        if (!parse_whole_int(rt_thread_policy_, policy) ||
            (!rt_thread_priority_.empty() && !parse_whole_int(rt_thread_priority_, priority))) {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                    "[RT] rt_thread_policy '%s' and rt_thread_priority '%s' must be whole integers",
                    rt_thread_policy_.c_str(), rt_thread_priority_.c_str());
            return CallbackReturn::ERROR;
        }
        if (!rt_thread_sched_in_range(policy, priority)) {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                    "[RT] rt_thread_policy %d with rt_thread_priority %d is not valid. Use 1 (SCHED_FIFO) or "
                    "2 (SCHED_RR) with priority 1-99, 0 (SCHED_OTHER) with priority 0, or -1 for the default.",
                    policy, priority);
            return CallbackReturn::ERROR;
        }
        if (mode_ == "virtual") {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),
                    "[RT] RT thread scheduling (policy %d, priority %d) is not used in virtual mode, which does "
                    "not connect RT.", policy, priority);
        } else if (!m_Drfl.set_rt_thread_priority(policy, priority)) {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                    "[RT] set_rt_thread_priority(%d, %d) refused. SCHED_FIFO (1) and SCHED_RR (2) need "
                    "CAP_SYS_NICE or an RLIMIT_RTPRIO of at least the priority.", policy, priority);
            return CallbackReturn::ERROR;
        } else {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),
                    "[RT] RT thread scheduling: policy %d, priority %d, applied when RT connects", policy, priority);
        }
    }
    const size_t expected_num_joints = (model_ == "p3020") ? g_k_p3020_num_joint : g_k_default_num_joint;
    if (model_ == "p3020") {
        ignored_joints_.insert(g_k_p3020_fixed_joint_index); // ignore joint 4 for p3020
    }

    // Do not hard-fail by parameter count. Different xacro variants may include
    // additional keys while still providing all required fields.
    if(info.hardware_parameters.size() < 6) {
        RCLCPP_WARN(
            rclcpp::get_logger("dsr_hw_interface2"),
            "Hardware parameter count seems low (%zu). Continuing with parsed keys.",
            info.hardware_parameters.size());
    }

    // robot has 6 (or 5) joints and 2 interfaces
    joint_position_.assign(expected_num_joints, 0);
    joint_velocities_.assign(expected_num_joints, 0);
    joint_position_command_.assign(expected_num_joints, 0);
    pre_joint_position_command_.assign(expected_num_joints, 0);
    joint_velocities_command_.assign(expected_num_joints, 0);

    if(expected_num_joints != info_.joints.size()) {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"), 
                "[on_init] Hardware joint size : %zu, expected : %zu", info.joints.size(), expected_num_joints);
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), 
                    "[on_init] Hardware name : %s, type : %s, plugin name : %s",
                    info_.name.c_str(), info_.type.c_str(), info_.hardware_plugin_name.c_str());

    for (const auto & joint : info_.joints)
    {
        RCLCPP_DEBUG(rclcpp::get_logger("dsr_hw_interface2"), 
            "[on_init] joint name : %s, type : %s,",
            joint.name.c_str(), joint.type.c_str());
        for (const auto & interface : joint.state_interfaces)
        {
            RCLCPP_DEBUG(rclcpp::get_logger("dsr_hw_interface2"), 
                    "[on_init] joint state interface name : %s ", 
                    interface.name.c_str());
            if(interface.name == "effort") {
                RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), 
                    "[on_init] Not Implemented effort interface.. ignored");
                continue;
            }
            joint_interfaces[interface.name].push_back(joint.name);
        }
        for (const auto & interface : joint.command_interfaces)
        {
            RCLCPP_DEBUG(rclcpp::get_logger("dsr_hw_interface2"),
                "[on_init] joint command_interfaces name : %s ",
                interface.name.c_str());
            if(interface.name == "effort") {
                RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),
                            "[on_init] Not Implemented effort interface.. ignored");
                continue;
            }
            joint_comm_interfaces[interface.name].push_back(joint.name);
        }
    }


//-----------------------------------------------------------------------------------------------------
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"_______________________________________________\n");
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    INITAILIZE");
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"_______________________________________________\n");

    // Try to connect to DRCF for 60 (120 * 0.5) sec.
    // Must outlast a DRCF cold boot: bringup often starts the emulator in parallel.
    bool is_connected = false;
    for (size_t retry = 0; retry < 120; ++retry) {
        is_connected = m_Drfl.open_connection(drcf_ip_, drcf_port_);
        if(!is_connected) {
            m_Drfl.close_connection();
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"Connecting failure.. retry...");
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            continue;
        }
        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"Connected to DRCF");
        break;
    }
    if(!is_connected)
    {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),"    DSRInterface::init() DRCF connecting ERROR!!!");
            return CallbackReturn::ERROR;
    }
    // Check whether DRCF loaded successfully for 10 sec..
    // Even thought, the server connected,
    // The drcf could still be in the booting process. 
    // Need to make sure it loaded successfully.
    // By making sure AUTHORITY and STANDBY_STATE.
    static bool get_control_access = false;
    static bool is_standby = false;
    get_control_access = false;
    is_standby = false;
    m_Drfl.set_on_monitoring_access_control([](const MONITORING_ACCESS_CONTROL access) {
        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"AUTHORITY : %s", to_str(access).c_str());
        if(MONITORING_ACCESS_CONTROL_GRANT == access) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"INITIAL AUTHORITY GRANTED !!!");
            get_control_access = true;
            is_standby = false; // previous standby state before getting authority is definitely useless.
        }
        if(MONITORING_ACCESS_CONTROL_LOSS == access) {
            get_control_access = false;
            is_standby = false; // previous standby state after losing authority is definitely useless.
        }
    });
    m_Drfl.set_on_monitoring_state([](const ROBOT_STATE state) {
        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"ROBOT_STATE : %s", to_str(state).c_str());
        if(STATE_STANDBY == state) {
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"INITIAL STATE_STANDBY !!!");
            is_standby = true;
        }else {
            is_standby = false;
        }
    });
    for (size_t retry = 0; retry < 10; ++retry, std::this_thread::sleep_for(std::chrono::milliseconds(1000))) {
        if(!get_control_access) {
            m_Drfl.ManageAccessControl(MANAGE_ACCESS_CONTROL_FORCE_REQUEST);
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"INITIAL MANAGE_ACCESS_CONTROL_FORCE_REQUEST called");
            continue;
        }
        if(!is_standby) {
            m_Drfl.set_robot_control(CONTROL_SERVO_ON);
            RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"INITIAL CONTROL_SERVO_ON called");
            continue;
        }
        if(get_control_access && is_standby)   break;
    }
    if(!(get_control_access && is_standby)) {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),"INITIAL STATE CALL FAILURE !!");
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"_______________________________________________\n"); 
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    OPEN CONNECTION");
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"_______________________________________________\n"); 

    //--- connect Emulator ? ------------------------------    
    if(mode_ == "virtual") {
        g_bIsEmulatorMode = true;
        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    Emulator Mode");
    } else {
        g_bIsEmulatorMode = false;
        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    Real Robot Mode");
    }

    //--- Get version -------------------------------------            
    SYSTEM_VERSION tSysVerion;
    memset(&tSysVerion, 0, sizeof(tSysVerion));
    // Not an assert: NDEBUG strips the asserted call along with the check, and a
    // release build is what ships. The struct stays zeroed on failure, which the
    // empty-version check below reports rather than silently passing it off as a
    // pre-3.0 controller.
    if(!m_Drfl.get_system_version(&tSysVerion)) {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                "Unable to read the system version from the controller. The RT stream "
                "address and the robot model check both depend on it.");
    }

    //--- Get DRCF version & convert to integer  ----------            
    m_nVersionDRCF = 0; 
    int k=0;
    for(int i=strlen(tSysVerion._szController); i>0; i--)
            if(tSysVerion._szController[i]>='0' && tSysVerion._szController[i]<='9')
                    m_nVersionDRCF += (tSysVerion._szController[i]-'0')*pow(10.0,k++);
    if(m_nVersionDRCF < 100000) m_nVersionDRCF += 100000; 
    if(strlen(tSysVerion._szController) == 0) {
        // RT address selection below keys off this value, so a failed read must not
        // pass silently as a pre-3.0 controller.
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                "Controller version came back empty; assuming %d. The RT stream "
                "address is chosen from this value, so RT connects to 'host'.",
                m_nVersionDRCF);
    }
                 
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    DRCF version = %s",tSysVerion._szController);
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    DRFL version = %s",m_Drfl.get_library_version());
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    m_nVersionDRCF = %d", m_nVersionDRCF);  //ex> M2.40 = 120400, M2.50 = 120500  
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    robot model = %s",
            tSysVerion._szRobotModel);
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"_______________________________________________\n");

    // The URDF and the MoveIt config are chosen by the 'model' argument at launch,
    // long before this connection exists, so a mismatch can be reported here but
    // not corrected.
    if(mode_ != "virtual" && strlen(tSysVerion._szRobotModel) > 0) {
        std::string reported = tSysVerion._szRobotModel;
        std::transform(reported.begin(), reported.end(), reported.begin(), ::tolower);
        // Composite names carry the arm model inside them: r100_m1509 is an M1509 on
        // an R100 base, m1013_dual is a pair of M1013s.
        if(model_.find(reported) == std::string::npos) {
            RCLCPP_WARN(rclcpp::get_logger("dsr_hw_interface2"),
                    "Robot model mismatch: the controller reports '%s' but 'model' was "
                    "launched as '%s'. The URDF, kinematics and MoveIt config in use "
                    "describe a different robot, so poses and planning will not match "
                    "the hardware. Relaunch with model:=%s.",
                    tSysVerion._szRobotModel, model_.c_str(), reported.c_str());
        }
    }

    m_Drfl.setup_monitoring_version(1); //Enabling extended monitoring functions

    if(m_Drfl.GetRobotState() != STATE_STANDBY)    {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"), "Expected State : Stanby, \
            but Actual State : %s ", to_str(m_Drfl.GetRobotState()).c_str());
        return CallbackReturn::ERROR;
    }

    //--- Set Robot mode : MANUAL or AUTO
    if(!m_Drfl.SetRobotMode(ROBOT_MODE_AUTONOMOUS)) {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"), "ROBOT_MODE_AUTONOMOUS Setting Failure !!"); 
        return CallbackReturn::ERROR;
    }

    //--- Set Robot mode : virual or real 
    ROBOT_SYSTEM eTargetSystem = ROBOT_SYSTEM_VIRTUAL;
    if(mode_ == "real") eTargetSystem = ROBOT_SYSTEM_REAL;
    if(!m_Drfl.SetRobotSystem(eTargetSystem)) {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"), "SetRobotSystem {%s} Setting Failure !!",
                mode_.c_str()); 
        return CallbackReturn::ERROR;
    }

    // Basically, Controller automatically servo-off after elapse time (5 min)
    // Deactivate it.
    m_Drfl.set_auto_servo_off(0, 5.0);

    // Virtual controller doesn't support real time connection.
    if(mode_ != "virtual") {
        // Where the RT stream is reachable depends on the controller generation:
        //   < 3.0    rt_host is ignored, RT is reachable on the robot IP.
        //   3.0-3.3  RT is reachable at rt_host, 192.168.137.50 when unset.
        //   >= 3.4   rt_host is ignored, RT is reachable on the robot IP.
        const bool rt_ip_set = !drcf_rt_ip_.empty() && drcf_rt_ip_ != g_k_unset_rt_ip;
        std::string rt_ip = drcf_ip_;
        if(m_nVersionDRCF >= g_k_drcf_v3_4) {
            if(rt_ip_set && drcf_rt_ip_ != drcf_ip_) {
                RCLCPP_WARN(rclcpp::get_logger("dsr_hw_interface2"),
                        "[RT] controller %d serves the RT stream on the robot IP. "
                        "'rt_host' (%s) is ignored, connecting to %s.",
                        m_nVersionDRCF, drcf_rt_ip_.c_str(), rt_ip.c_str());
            }
        } else if(m_nVersionDRCF >= g_k_drcf_v3) {
            if(rt_ip_set) {
                rt_ip = drcf_rt_ip_;
            } else {
                rt_ip = g_k_legacy_rt_ip;
                RCLCPP_WARN(rclcpp::get_logger("dsr_hw_interface2"),
                        "[RT] controller %d is older than 3.4, where the RT stream is not "
                        "reachable on the robot IP. 'rt_host' is unset, falling back to %s. "
                        "Set 'rt_host' if this controller uses a different address.",
                        m_nVersionDRCF, rt_ip.c_str());
            }
        }
        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),
                "[RT] connecting to %s:12347", rt_ip.c_str());

        if (!m_Drfl.connect_rt_control(rt_ip)) {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
                    "Unable to connect RT control stream to '%s' (UDP 12347). "
                    "Check with: sudo nmap -sU -p 12347 %s", rt_ip.c_str(), rt_ip.c_str());
            return CallbackReturn::FAILURE;
        }
        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "Connected RT control stream");
        const std::string version   = "v1.0";
        const float       period    = 0.001;
        const int         losscount = 4;
        if (!m_Drfl.set_rt_control_output(version, period, losscount)) {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"), "Unable to set RT control output");
            return CallbackReturn::FAILURE;
        }

        if (!m_Drfl.start_rt_control()) {
            RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"), "Unable to start RT control");
            return CallbackReturn::FAILURE;
        }

        RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "Setting velocity and acceleration limits");
        float limit[6] = {70.0f,70.0f,70.0f,70.0f,70.0f,70.0f};
        if (!m_Drfl.set_velj_rt(limit)) return CallbackReturn::ERROR;
        if (!m_Drfl.set_accj_rt(limit)) return CallbackReturn::ERROR;
    }

    m_Drfl.set_safety_mode(SAFETY_MODE_AUTONOMOUS,SAFETY_MODE_EVENT_MOVE);
    {
        std::lock_guard<std::mutex> lock(g_drfl_map_mutex);
        g_drfl_instances[info_.name] = &m_Drfl;
        g_active_drfl = &m_Drfl;
    }
    return CallbackReturn::SUCCESS;
}

CallbackReturn DRHWInterface::on_activate(const rclcpp_lifecycle::State &)
{
    if (mode_ != "real") {
        return CallbackReturn::SUCCESS;
    }

    position_seeded_ = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    double previous_stamp = 0.0;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto data = m_Drfl.read_data_rt();
        const double stamp = data ? data->time_stamp : 0.0;
        std::array<double, g_k_default_num_joint> positions;
        size_t count = 0;
        if (std::isfinite(stamp) && stamp > 0.0) {
            for (size_t i = 0; i < positions.size(); ++i) {
                if (!ignored_joints_.count(i)) {
                    positions[count++] = static_cast<float>(data->actual_joint_position[i] * (M_PI / 180.0f));
                }
            }
        }
        if (count != 0 && count == joint_position_.size() && count == joint_position_command_.size() &&
            count == pre_joint_position_command_.size() &&
            std::all_of(positions.begin(), positions.begin() + count, [](double p) { return std::isfinite(p); })) {
            // A non-null SDK buffer alone does not establish that the stream is live.
            if (previous_stamp > 0.0 && stamp > previous_stamp && std::chrono::steady_clock::now() < deadline) {
                // Exported interfaces already point into these vectors.
                std::copy_n(positions.begin(), count, joint_position_.begin());
                std::copy_n(positions.begin(), count, joint_position_command_.begin());
                std::copy_n(positions.begin(), count, pre_joint_position_command_.begin());
                std::fill(joint_velocities_command_.begin(), joint_velocities_command_.end(), 0.0);
                last_rt_time_stamp_ = stamp;
                last_rt_change_ = last_tick_ = std::chrono::steady_clock::now();
                rt_stale_count_ = 0;
                rt_stale_reported_ = false;
                position_seeded_ = true;
                return CallbackReturn::SUCCESS;
            }
            previous_stamp = stamp;
        } else {
            previous_stamp = 0.0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"),
        "Hardware activation refused: no complete finite position feedback with advancing RT timestamps");
    return CallbackReturn::FAILURE;
}

CallbackReturn DRHWInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
    position_seeded_ = false;
    return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DRHWInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

    for(size_t i=0; i<joint_interfaces["position"].size(); i++) {
        state_interfaces.emplace_back(joint_interfaces["position"][i], "position", &joint_position_[i]);
    }
    // TODO(songms, yurirocha15) support velocity control.
    for(size_t i=0; i<joint_interfaces["velocity"].size(); i++) {
        state_interfaces.emplace_back(joint_interfaces["velocity"][i], "velocity", &joint_velocities_[i]);
    }
    // TODO(songms, yurirocha15) support effort control.
    for(size_t i=0; i<joint_interfaces["effort"].size(); i++) {
        state_interfaces.emplace_back(joint_interfaces["effort"][i], "effort", &joint_effort_[i]);
    }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DRHWInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
    if (mode_ == "virtual") {
        pre_joint_position_command_ = joint_position_command_;
    }
    for(size_t i=0; i<joint_comm_interfaces["position"].size(); i++) {
        command_interfaces.emplace_back(joint_comm_interfaces["position"][i], "position", &joint_position_command_[i]);
    }
    for(size_t i=0; i<joint_comm_interfaces["velocity"].size(); i++) {
        command_interfaces.emplace_back(joint_comm_interfaces["velocity"][i], "velocity", &joint_velocities_command_[i]);
    }
    // TODO(songms, yurirocha15) support effort control.
    for(size_t i=0; i<joint_comm_interfaces["effort"].size(); i++) {
        command_interfaces.emplace_back(joint_comm_interfaces["effort"][i], "effort", &joint_effort_command_[i]);
    }
  return command_interfaces;
}


return_type DRHWInterface::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    const size_t expected_num_joints = joint_position_.size();
    if(mode_ == "real") {
        const LPRT_OUTPUT_DATA_LIST data = m_Drfl.read_data_rt();
        if(nullptr == data) {
            RCLCPP_WARN(rclcpp::get_logger("dsr_hw_interface2"),
                                    "[read] read_data_rt retrieves nullptr");
            return return_type::ERROR;
        }
        // A repeated RT buffer is only detectable here: joint_state_broadcaster
        // re-stamps every sample with the publish time, so downstream age checks
        // cannot see the stall. The stream and this loop free-run at similar
        // rates, so single repeats are beat frequency and must not be reported;
        // only a sample held well past one control period is a real stall.
        const auto now_rt = std::chrono::steady_clock::now();
        if(data->time_stamp == last_rt_time_stamp_) {
            ++rt_stale_count_;
            const double held = std::chrono::duration<double>(now_rt - last_rt_change_).count();
            if(held > g_k_rt_stale_timeout_s * std::max(1.0, 100.0 / std::max(1, update_rate_))) {
                rt_stale_reported_ = true;
                RCLCPP_WARN_THROTTLE(rclcpp::get_logger("dsr_hw_interface2"),
                        rt_log_clock_, 1000,
                        "[read] RT data is stale: time_stamp %.6f unchanged for %.2f s "
                        "(%lu cycles). /joint_states is repeating the last received sample.",
                        data->time_stamp, held, static_cast<unsigned long>(rt_stale_count_));
            }
        } else {
            if(rt_stale_reported_) {
                RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),
                        "[read] RT data resumed after %lu stale cycle(s)",
                        static_cast<unsigned long>(rt_stale_count_));
                rt_stale_reported_ = false;
            }
            rt_stale_count_ = 0;
            last_rt_time_stamp_ = data->time_stamp;
            last_rt_change_ = now_rt;
        }
        for(size_t idx_control=0, idx_ros=0; idx_control < g_k_default_num_joint; idx_control++) {
            if (ignored_joints_.find(idx_control) != ignored_joints_.end()) {
                continue;
            }
            joint_position_[idx_ros] = static_cast<float>(data->actual_joint_position[idx_control] * (M_PI / 180.0f));
            joint_velocities_[idx_ros] = static_cast<float>(data->actual_joint_velocity[idx_control] * (M_PI / 180.0f));
            idx_ros++;
        }
    }else if(mode_ == "virtual") {
        LPROBOT_POSE pose = m_Drfl.GetCurrentPose();
        if(nullptr == pose) {
            RCLCPP_WARN(rclcpp::get_logger("dsr_hw_interface2"),
                                    "[read] GetCurrentPose retrieves nullptr");
            return return_type::ERROR; //? what effection of this to control node 
        }
        for(size_t idx_control=0, idx_ros=0; idx_control < g_k_default_num_joint; idx_control++) {
            if (ignored_joints_.find(idx_control) != ignored_joints_.end()) {
                continue;
            }
            joint_position_[idx_ros++] = deg2rad(pose->_fPosition[idx_control]);
        }
    }else {
        RCLCPP_ERROR(rclcpp::get_logger("dsr_hw_interface2"), 
                "'mode' is neither 'real' nor 'virtual.'" );
    }
    // RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "[READ] joint_position_  : {%.3f, %.3f, %.3f, %.3f, %.3f, %.3f}"
    //     ,joint_position_[0]
    //     ,joint_position_[1]
    //     ,joint_position_[2]
    //     ,joint_position_[3]
    //     ,joint_position_[4]
    //     ,joint_position_[5]);
  return return_type::OK;
}

bool positionCommandRunning(const std::vector<double>& lhs, const std::vector<double>& rhs) {
    double var = 0;
    for(size_t i=0; i<lhs.size(); i++) {
        var += abs(lhs[i] - rhs[i]);
    }
    return var >= 0.0001;
}

vector<vector<float>> joint_position_commands;

return_type DRHWInterface::write(const rclcpp::Time &, const rclcpp::Duration &dt)
{
    if (mode_ == "real" && !position_seeded_) {
        return return_type::OK;
    }

    // RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "[WRITE] dt  : %.3f", float(dt.seconds()) );
    // RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "[WRITE] joint_position_command_  : {%.3f, %.3f, %.3f, %.3f, %.3f, %.3f}"
    //         ,joint_position_command_[0]
    //         ,joint_position_command_[1]
    //         ,joint_position_command_[2]
    //         ,joint_position_command_[3]
    //         ,joint_position_command_[4]
    //         ,joint_position_command_[5]);
    // RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"), "[WRITE] joint_velocities_command_  : {%.3f, %.3f, %.3f, %.3f, %.3f, %.3f}"
    //         ,joint_velocities_command_[0]
    //         ,joint_velocities_command_[1]
    //         ,joint_velocities_command_[2]
    //         ,joint_velocities_command_[3]
    //         ,joint_velocities_command_[4]
    //         ,joint_velocities_command_[5]);

    // Measure CPU loop duration for REAL servo timing
    auto now_cpu = std::chrono::steady_clock::now();
    double real_loop_dt = std::chrono::duration<double>(now_cpu - last_tick_).count();
    last_tick_ = now_cpu;

    // dt provided by controller_manager
    const double dt_sec = dt.seconds();

    // Expected control period from update_rate_ (Hz → seconds)
    double desired_period = 0.0;
    if (update_rate_ > 0)
        desired_period = 1.0 / static_cast<double>(update_rate_);

    // REAL mode: filter unstable dt cycles
    if (mode_ == "real" && desired_period > 0.0)
    {
        double min_dt = desired_period * g_k_dt_window_lo;
        double max_dt = desired_period * g_k_dt_window_hi;

        if (dt_sec < min_dt || dt_sec > max_dt)
        {
            RCLCPP_WARN(
                rclcpp::get_logger("dsr_hw_interface2"),
                "[REAL] Skip dt=%.6f (expected=%.6f, allowed=[%.6f, %.6f])",
                dt_sec, desired_period, min_dt, max_dt
            );
            return return_type::OK;
        }
    }

    double effective_dt = dt_sec;
    if (mode_ == "virtual")
    {
        if (update_rate_ > 10)
        {
            RCLCPP_DEBUG(rclcpp::get_logger("dsr_hw_interface2"),"[DEBUG] update_rate_=%d Hz exceeds recommended 10 Hz",update_rate_);
        }

        double desired_period_virtual = (update_rate_ > 0) ? desired_period : 0.1;        // If update_rate_ is invalid, fallback to 10Hz (0.1s)
        double min_dt = desired_period_virtual * g_k_dt_window_lo;
        double max_dt = desired_period_virtual * g_k_dt_window_hi;

        if (dt_sec < min_dt || dt_sec > max_dt)
        {
            RCLCPP_DEBUG(
                rclcpp::get_logger("dsr_hw_interface2"),
                "[VIRTUAL] Skip dt=%.6f (expected=%.6f, allowed=[%.6f, %.6f])",
                dt_sec, desired_period_virtual, min_dt, max_dt
            );
            return return_type::OK;
        }
        effective_dt = dt_sec;
    }

    // Accumulate simulated time
    total_time_sec_ += effective_dt;

    if (positionCommandRunning(pre_joint_position_command_, joint_position_command_))
    {
        if (idle_)
        {
            m_Drfl.set_safety_mode(SAFETY_MODE_AUTONOMOUS, SAFETY_MODE_EVENT_MOVE);
            idle_ = false;
        }

        // Convert rad → deg
        float pos[g_k_default_num_joint];
        float vel[g_k_default_num_joint];
        for (size_t idx_control = 0, idx_ros = 0; idx_control < g_k_default_num_joint; idx_control++)
        {
            if (ignored_joints_.find(idx_control) != ignored_joints_.end()) {
                pos[idx_control] = 0.0f;
                vel[idx_control] = 0.0f;
            }
            else {
                pos[idx_control] = static_cast<float>(joint_position_command_[idx_ros] * (180.0 / M_PI));
                vel[idx_control] = static_cast<float>(joint_velocities_command_[idx_ros] * (180.0 / M_PI));
                idx_ros++;
            }
        }

        // Select control API
        std::string cmd_type;
        bool submitted = false;
        if (mode_ == "real")
        {
            float acc[g_k_default_num_joint] = {0,0,0,0,0,0};
            const float margin = 20.0f;
            // real_loop_dt spans the gap since the previous write(), which on the
            // first cycle covers the whole connect sequence. Clamp to the window
            // the guard above accepts so no command asks for a huge target time.
            const double loop_dt = (desired_period > 0.0)
                    ? std::clamp(real_loop_dt,
                                 desired_period * g_k_dt_window_lo,
                                 desired_period * g_k_dt_window_hi)
                    : real_loop_dt;
            float servo_time = static_cast<float>(loop_dt * margin);

            submitted = m_Drfl.servoj_rt(pos, vel, acc, servo_time);
            cmd_type = "servoj_rt";
        }
        else  // virtual
        {
            float target_vel_acc[g_k_default_num_joint] = {70,70,70,70,70,70};
            submitted = m_Drfl.amovej(pos, target_vel_acc, target_vel_acc);
            cmd_type = "amovej";
        }

        // Debug logging
        // RCLCPP_INFO(
        //     rclcpp::get_logger("dsr_hw_interface2"),
        //     "[WRITE] t=%.6f | mode_=%s | dt=%.6f → eff=%.6f\n"
        //     "        update_rate_=%d (period=%.6f)\n"
        //     "        pos={%.3f %.3f %.3f %.3f %.3f %.3f} deg\n"
        //     "        vel={%.3f %.3f %.3f %.3f %.3f %.3f} deg/s\n"
        //     "        cmd=%s",
        //     total_time_sec,
        //     mode_.c_str(),
        //     dt_sec, effective_dt,
        //     update_rate_, desired_period,
        //     pos[0], pos[1], pos[2], pos[3], pos[4], pos[5],
        //     vel[0], vel[1], vel[2], vel[3], vel[4], vel[5],
        //     cmd_type.c_str()
        // );

        if (submitted) {
            pre_joint_position_command_ = joint_position_command_;
        } else {
            RCLCPP_ERROR_THROTTLE(
                rclcpp::get_logger("dsr_hw_interface2"), rt_log_clock_, 1000,
                "%s submission failed; retaining previous command reference", cmd_type.c_str());
        }
        return return_type::OK;
    }
    idle_ = true;
    return return_type::OK;
}


DRHWInterface::~DRHWInterface()
{
    m_Drfl.stop_rt_control();
    // To-do : Update disconnection function in controller version v3.6
    // m_Drfl.disconnect_rt_control();
    m_Drfl.close_connection();

    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"_______________________________________________\n"); 
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"    CONNECTION IS CLOSED");
    RCLCPP_INFO(rclcpp::get_logger("dsr_hw_interface2"),"_______________________________________________\n"); 
}

}

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  dsr_hardware2::DRHWInterface, hardware_interface::SystemInterface)
