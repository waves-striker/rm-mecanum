四轮麦轮控制

模块功能：

classic.c：输入底盘三个速度，输出四个轮子的目标转速
rc.c：把 DR16 遥控器的无线电信号，变成 -1 ~ +1 的摇杆值和 1/2/3 的开关档位
main.c：主循环，调用了classic.c，rc.c，motor.c，pid.c