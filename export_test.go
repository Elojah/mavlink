package mavlink

// CRC returns the checksum of p alone, without a CRC_EXTRA.
func CRC(p []byte) uint16 {
	crc := crcInit
	for _, b := range p {
		crc = accumulate(crc, b)
	}

	return crc
}
