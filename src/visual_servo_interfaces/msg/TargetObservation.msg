# One visual observation. Every field describes the same processed image.
std_msgs/Header header      # stamp = acquisition time of the source image (not processing time)
bool detected               # a blob passed the area and circularity checks
float32 error               # (u - width/2) / (width/2), positive = target right of centre; 0 if not detected
float32 area                # contour area / image area, [0, 1]; 0 if not detected
float32 circularity         # 4*pi*A/P^2 of the selected contour; 0 if not detected
float32 processing_time     # wall-clock seconds spent processing this image
