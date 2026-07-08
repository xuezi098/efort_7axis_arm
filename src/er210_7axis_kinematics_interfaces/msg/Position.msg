# 坐标类型 1：关节坐标 2：笛卡尔坐标
uint8 pose_type
# 请求位置，笛卡尔坐标，x y z r p y(绕z y x轴旋转) 或 关节坐标1-6
float64[] pose