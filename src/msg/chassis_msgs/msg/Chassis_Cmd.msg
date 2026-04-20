    Header      header

	
	bool           auto_drive_swt
	uint8          vehicbattery_control                        #电车专用信号
	bool           epb_ctr_flag
	bool           epb_swt                                                  #手刹开关
    bool           horn_swt

	bool            drive_ctr_flag                                      #油门驱动控制标志位 ，标志位给1，才能进行油门控制
	uint8          control_mode                                      #  0：油门控制  1：转速控制  2：扭矩值控制 3：扭矩百分比控制
	uint8          throttle_rqst
	float32      speedctr_value_rqst                         #转速控制值
	float32      torquectr_value_rqst                        #扭矩控制值

	bool           gear_ctr_flag                                         #档位控制标志位 ，标志位给1，才能进行档位控制
	uint8          select_gear                                            # 0：未激活  1：P档    2：N档    3：D档    4：R档


	bool          brake_ctr_flag
	float32     brk_acceleration_rqst                        #制动减加速的（最大-6）

	bool          steeringwheel_ctr_flag                   
	float32     steering_angle_rqst

        bool               light_ctr_flag                                                           #0：未激活   1：光灯控制标志位
        bool               left_light_swt
        bool               right_light_swt
        uint8              light_swt
        
        bool               PTO_swt       
        uint8              BBM_swt
        
		uint8              SaddleHitch_offswt      #鞍座搭摘挂操作开关