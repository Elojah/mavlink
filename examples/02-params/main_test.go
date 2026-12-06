package main

func Example() {
	main()

	// Output:
	// 1/3 BATT_CAPACITY = 5200 (MAV_PARAM_TYPE_REAL32)
	// 2/3 SYSID_THISMAV = 1 (MAV_PARAM_TYPE_UINT8)
	// 3/3 WPNAV_SPEED = 500 (MAV_PARAM_TYPE_REAL32)
	// set BATT_CAPACITY = 3300
	// read BATT_CAPACITY = 3300
	// param: BATT_CAPACTY: does not exist
}
