package main

func Example() {
	main()

	// Output:
	// v2 #0 from 1/1, 6 bytes: HEARTBEAT MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4
	// v2 #1 from 1/1, 16 bytes: ATTITUDE roll 0.10, pitch -0.05, yaw 1.50
	// v2 #3 from 1/1, 12 bytes: STATUSTEXT MAV_SEVERITY_WARNING "Low battery"
	// v1 #0 from 1/190, 31 bytes: SYS_STATUS 11100 mV, 15%
	// dropped: 2
}
