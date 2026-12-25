# One TOF pixel from an NLink_TOFSense_M_Frame0 UART frame.
float32 distance        # metres, signed (raw int24 / 1e6; manual: 0x0781e0 = 492000 -> 492 mm)
uint8 status            # dis_status, see TOFSense-M datasheet table 4 (0 = valid)
uint16 signal_strength  # raw signal strength, 0..65535
