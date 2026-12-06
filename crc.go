package mavlink

// crcInit is CRC-16/MCRF4XX's initial value.
const crcInit uint16 = 0xFFFF

// accumulate adds b to crc, MAVLink's checksum: CRC-16/MCRF4XX, the X.25 polynomial reflected (0x8408), from 0xFFFF,
// without a final XOR. Computed rather than looked up, so that no table sits in a microcontroller's RAM.
func accumulate(crc uint16, b byte) uint16 {
	t := b ^ byte(crc&0xFF)
	t ^= t << 4

	return crc>>8 ^ uint16(t)<<8 ^ uint16(t)<<3 ^ uint16(t)>>4
}

// checksum returns the checksum of a frame: p, its bytes from after the start of frame to the end of the payload,
// then the message's CRC_EXTRA.
func checksum(p []byte, extra uint8) uint16 {
	crc := crcInit
	for _, b := range p {
		crc = accumulate(crc, b)
	}

	return accumulate(crc, extra)
}
