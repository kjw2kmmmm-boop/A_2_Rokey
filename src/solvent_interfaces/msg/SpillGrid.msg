# 바닥 측정 격자. 경계 배열 길이 = width/height + 1. data는 y행, x열 순서.
std_msgs/Header header
int8 OUTSIDE=-2
int8 UNKNOWN=-1
int8 CLEAN=0
int8 WET=1
uint32 width
uint32 height
float64[] x_edges_m
float64[] y_edges_m
int8[] data
