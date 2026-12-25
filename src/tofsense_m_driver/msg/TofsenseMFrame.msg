# One decoded NLink_TOFSense_M_Frame0 frame (UART output mode).
std_msgs/Header header

uint8 id                 # module ID
uint32 system_time_ms    # sensor uptime at capture, milliseconds
uint8 pixel_count        # 64 for 8x8 mode, 16 for 4x4 mode
TofsenseMPixel[] pixels  # protocol order, pixel 0 .. pixel_count-1
