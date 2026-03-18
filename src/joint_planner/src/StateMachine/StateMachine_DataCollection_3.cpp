#include "StateMachine_DataCollection_3.h"

namespace planner_sm
{
    Status PlannerStateMachine::initial_state(const Event *const event)
    {
        Status status = fsm::Status::IGNORED_STATUS;
        switch (event->signal)
        {
            case Signal::ENTRY_SIG:
            {
                RCLCPP_INFO(_node->get_logger(), "PlannerStateMachine: Initial state");

                /* get hardware joint names set up from ros parameters */
                auto joint_names = _node->declare_parameter<std::vector<std::string>>("hw.joint_names", {});
                if (joint_names.empty()) 
                {
                    RCLCPP_ERROR(_node->get_logger(), "Parameter 'hw.joint_names' is empty. Please set it in YAML.");
                }

                /* get default gains set up from ros parameters */
                _node->declare_parameter("default_gains.kps", std::vector<double>(joint_names.size(), 0.0f));
                std::vector<double> tmp;
                _default_kps.reserve(joint_names.size());
                _node->get_parameter("default_gains.kps", tmp);
                _default_kps.assign(tmp.begin(), tmp.end());

                _node->declare_parameter("default_gains.kds", std::vector<double>(joint_names.size(), 0.0f));
                _default_kds.reserve(joint_names.size());
                _node->get_parameter("default_gains.kds", tmp);
                _default_kds.assign(tmp.begin(), tmp.end());

                _node->declare_parameter("positions.standing", std::vector<double>(joint_names.size(), 0.0f));
                _standing_joint_pos.reserve(joint_names.size());
                _node->get_parameter("positions.standing", tmp);
                _standing_joint_pos.assign(tmp.begin(), tmp.end());

                _node->declare_parameter("positions.default", std::vector<double>(joint_names.size(), 0.0f));
                _default_joint_pos.reserve(joint_names.size());
                _node->get_parameter("positions.default", tmp);
                _default_joint_pos.assign(tmp.begin(), tmp.end());

                

                /* set default gains */
                _actuator_interface->set_gains(_default_kps, _default_kds);

                /* set joint names */
                _actuator_interface->set_joint_names(joint_names);
                _robot_interface->set_joint_names(joint_names);

                _start_timer();
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::EXIT_SIG:
            {
                _stop_timer();
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::TIMEOUT_3S_SIG:
            {
                /* transient to configuration state */
                _state = (fsm::FSM::StateHandler)&PlannerStateMachine::configuration_state;
                status = fsm::Status::TRAN_STATUS;
                break;
            }
            
        }

        return status;
    }

    Status PlannerStateMachine::configuration_state(const Event *const event)
    {
        Status status = fsm::Status::IGNORED_STATUS;
        switch (event->signal)
        {
            case Signal::ENTRY_SIG:
            {
                RCLCPP_INFO(_node->get_logger(), "PlannerStateMachine: Configuration state");
                _start_timer();
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::EXIT_SIG:
            {
                _stop_timer();
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::TIMEOUT_3S_SIG:
            {
               if(_robot_interface->is_ready())
               {
                    _state = (fsm::FSM::StateHandler)&PlannerStateMachine::pre_planning_state;
                    status = fsm::Status::TRAN_STATUS;
                    break;
               }
               else
               {
                    status = fsm::Status::HANDLED_STATUS;
                    break;
               }
                // _state = (fsm::FSM::StateHandler)&PlannerStateMachine::planning_state;
                // status = fsm::Status::TRAN_STATUS;
                // break;
            }
        }

        return status;
    }

    Status PlannerStateMachine::pre_planning_state(const Event *const event)
    {
        Status status = fsm::Status::IGNORED_STATUS;
        switch (event->signal)
        {
            case Signal::ENTRY_SIG:
            {
                RCLCPP_INFO(_node->get_logger(), "PlannerStateMachine: Pre Planning state");
                _start_timer();
                _counter = 0;
                _time_end = 7; // seconds
                _max_counter = static_cast<uint16_t>(_time_end / _sampling_time);

                // Lhip->Lcalf, R_hip->R_calf, Ltoe Rtoe
                _first_joint_positions_cmds = {
                    0.0, 0.0, 0.78539816339, -1.57079632679,
                    0.0, 0.0, 0.78539816339, -1.57079632679, 
                    0.78539816339, 0.78539816339
                };

                _first_joint_pos = _robot_interface->get_joint_positions(); //! shape 5


                /* set default gains */
                _actuator_interface->set_gains(_default_kps, _default_kds);

                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::EXIT_SIG:
            {
                _stop_timer();
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::TIMEOUT_5MS_SIG:
            {
                _counter++; // increment until reach time target
                // RCLCPP_INFO(_node->get_logger(), "PlannerStateMachine: Pre Planning state: OK 5MS");
                
                std::vector<float> joint_pos_cmds(10, 0.0); //! shape 10
                float alpha = static_cast<float>(_counter) / _max_counter;
                static const std::vector<uint8_t> observered_joint_ids = {4, 5, 6, 7, 8}; // left leg joints
                for(size_t index = 0; index < _first_joint_pos.size(); index++)
                {
                    joint_pos_cmds[index] = (1 - alpha) * _first_joint_pos[index] + alpha * _first_joint_positions_cmds[index];
                }
                // for(size_t index = 0; index < observered_joint_ids.size(); index++)
                // {
                //     joint_pos_cmds[observered_joint_ids[index]] = (1 - alpha) * _first_joint_pos[observered_joint_ids[index]] + alpha * _first_joint_positions_cmds[index];
                // }

                /* Send the filtered command to the actuator interface */
                _actuator_interface->send_command(joint_pos_cmds);
                _actuator_interface->send_command_debug(joint_pos_cmds);

                if(_counter < _max_counter)
                {
                    status = fsm::Status::HANDLED_STATUS;
                    break;
                }
                _counter = 0; // reset wait counter
           

                /* First configuration of the Planner plan is reached, transient to planning state*/
               _state = (fsm::FSM::StateHandler)&PlannerStateMachine::planning_state;
                status = fsm::Status::TRAN_STATUS;
                break;
            }

        }

        return status;
    }    

    Status PlannerStateMachine::planning_state(const Event *const event)
    {
        Status status = fsm::Status::IGNORED_STATUS;
        switch (event->signal)
        {
            case Signal::ENTRY_SIG:
            {
                RCLCPP_INFO(_node->get_logger(), "PlannerStateMachine: Planning state");
                _start_timer();
                _counter = 0.0;
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::EXIT_SIG:
            {
                _stop_timer();
                _counter = 0.0;
                _start_rl = false;
                _end_rl = false;
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::START_BUTTON_3S:
            {
                status = fsm::Status::HANDLED_STATUS;
                _start_rl = true; 
                break;
            }

            case Signal::BACK_BUTTON_PRESSED:
            {
                status = fsm::Status::HANDLED_STATUS;
                _end_rl = true; 
                break;
            }

            case Signal::TIMEOUT_5MS_SIG:
            {
                /* Initialize value */
                static std::vector<int> observered_ids = {4, 3, 2, 1, 0}; // toe -> hip
                static std::vector<float> init_q = {
                    0.78539816339, // toe
                    -0.885,
                    0.2177,
                    0.15,
                    0.0 // hip
                };

                static float init_phases = 0.0;
                static float f0 = 0.1;
                static float fT = 10.0;

                static int test_case_index = 0;
                static std::vector<std::vector<float>> gains = {
                    {60.0, 2.0}, // condition 0
                    {145.0, 5.0}, // condition 1
                    {250.0, 10.0}, // condition 2
                }; 
                static std::vector<float> chirp_amplitudes = {
                    0.5, // condition 0
                    0.3, // condition 1
                    0.7, // condition 2
                };
                static std::vector<float> chirp_Ts = {
                    20.0, // condition 0
                    30.0, // condition 1
                    40.0, // condition 2
                };
                static std::vector<int> gain_conds = {0, 1, 2};
                static std::vector<int> amp_conds = {0, 1, 2};
                static std::vector<int> Ts_conds = {0, 1, 2};
                static std::vector<std::array<int, 4>> test_case;
                for(auto& joint_id : observered_ids)
                    for(auto& gain_id : gain_conds)
                        for(auto& amp_id : amp_conds)
                            for(auto& ts_id : Ts_conds) test_case.push_back({joint_id, gain_id, amp_id, ts_id});
                static auto test_case_it = test_case.begin();
    
                static std::vector<float> joint_position_cmds;

                /* Check key event */
                if(!_start_rl)
                {
                    status = fsm::Status::HANDLED_STATUS;
                    break;
                }

                if(_end_rl)
                {
                    _state = (fsm::FSM::StateHandler)&PlannerStateMachine::configuration_state;
                    status = fsm::Status::TRAN_STATUS;
                    _counter = 0.0;

                    break;
                }

            

                /* Normal case, perform planning
                    Compute joint commands and send joint commands
                */                
                /* Chirp signal */
                // This chirp signal osilcate around current joint position  
                const auto& tc = *test_case_it;
                int joint_index   = tc[0];
                int gaincond_idx  = tc[1];
                int ampcond_idx   = tc[2];
                int Tscond_idx    = tc[3]; 
                
                float t = _counter * _sampling_time;
                float c = (fT - f0) / chirp_Ts[Tscond_idx];
                float signal = init_q[joint_index] + chirp_amplitudes[ampcond_idx] * std::sin(
                    init_phases + 2.0f * 3.14159 * (0.5 * c * t * t + f0 * t)
                );
                joint_position_cmds[joint_index] = signal;


                /* Check valid joint cmds */
                bool is_nan = std::any_of(joint_position_cmds.begin(), joint_position_cmds.end(), [](float val) { return std::isnan(val); });
                bool is_inf = std::any_of(joint_position_cmds.begin(), joint_position_cmds.end(), [](float val) { return std::isinf(val); });
                if(is_nan || is_inf)
                {
                    RCLCPP_ERROR(_node->get_logger(), "PlannerStateMachine: Joint position commands contain NaN or Inf values");
                    status = fsm::Status::IGNORED_STATUS;
                    break;
                }

                if(t > chirp_Ts[Tscond_idx])
                {
                    
                    _counter = 0.0;
                    test_case_it++;
                    if(test_case_it != test_case.end())
                    {
                        _state = (fsm::FSM::StateHandler)&PlannerStateMachine::configuration_state;
                        status = fsm::Status::TRAN_STATUS;
                    }
                    else
                    {
                        _state = (fsm::FSM::StateHandler)&PlannerStateMachine::finished_state;
                        status = fsm::Status::TRAN_STATUS;
                    }
                    break;
                }
                _counter++;

                /* Send the filtered command to the actuator interface */ 
                std::vector<float> kps = _default_kps;
                std::vector<float> kds = _default_kds;
                kps[joint_index] = gains[gaincond_idx][0];
                kds[joint_index] = gains[gaincond_idx][1];
                _actuator_interface->set_gains(kps, kds);
                _actuator_interface->send_command(joint_position_cmds);
                _actuator_interface->send_command_debug(joint_position_cmds);
                status = fsm::Status::HANDLED_STATUS;
                break;
            }
        }

        return status;
    }

    Status PlannerStateMachine::finished_state(const Event *const event)
    {
        Status status = fsm::Status::IGNORED_STATUS;
        switch (event->signal)
        {
            case Signal::ENTRY_SIG:
            {
                RCLCPP_INFO(_node->get_logger(), "PlannerStateMachine: Finished state");
                _start_timer();
                status = fsm::Status::HANDLED_STATUS;
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            case Signal::EXIT_SIG:
            {
                _stop_timer();
                status = fsm::Status::HANDLED_STATUS;
                break;
            }

            // case Signal::TIMEOUT_1S_SIG:
            // {
            //     /* Transient to configuration state */
            //     _state = (fsm::FSM::StateHandler)&PlannerStateMachine::configuration_state;
            //     status = fsm::Status::TRAN_STATUS;
            //     break;
            // }
            // case Signal::START_BUTTON_3S:
            // {
            //     /* Transient to configuration state */
            //     _state = (fsm::FSM::StateHandler)&PlannerStateMachine::configuration_state;
            //     status = fsm::Status::TRAN_STATUS;
            //     break;
            // }
        }

        return status;
    }
}