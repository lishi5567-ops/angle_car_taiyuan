                
                Header          header
                uint8              chassis_st
                uint8              energy
                bool               trailer_st                                                    #挂车状态   0：无挂车  1：有挂车
                bool               tyre_st                                                         #轮胎状态   0：正常       1：异常

                float32          vehicle_speed
                float32          engine_speed             
                bool               epb_st 

                int8              current_gear
                uint8             current_throttle             
                float32          current_torque                                           #当前扭矩返回值

                bool               brake_st                                                         #是否制动
                uint8              brake_percent                                            #刹车踏板介入百分比
                     

                float32          steeringwheel_angle
                uint8             extcontrol_mode                                         # 4：为外部转角控制
                bool               steeringwheel_intervention

                uint8              light_st                                                             #0：未激活   1：近光灯开启 2：远光灯开启
                bool               left_light_st
                bool               right_light_st

 
                bool              ldoor_st
                bool              rdoor_st
                bool              lwindow_st                                                        #主驾门窗升降状态
                bool              rwindow_st                                                        #副驾门窗升降状态


                uint8             button_st                                                           #紧急制动按钮状态    

         

                float32         cargo_weight                                                    #货物重量       
                float32         pitch_angle                                                        #坡度                FAST2  发送单位为度，ZF为deg
                uint8            equipment_st                                                    # 0：中位  1： 关闭   4：  打开

                uint16          ISG_operate_hint
                uint16          ISG_work_st
###########################      车俩故障码         ########################################

                uint16           ebs_fmi                                 #  制动系统FMI
                uint16           vcu_fmi                                 #  VCU系统FMI
                uint16           ehps_fmi                              #  转向系统FMI

                uint32          ebs_spn                                 # 制动系统SPN
                uint32          vcu_spn                                 #  VCU系统SPN
                uint32          ehps_spn                              #  转向系统SPN