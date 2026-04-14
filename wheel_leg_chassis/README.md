# 电机

## yaw

下面电机为yaw，控制ID(Slave ID)：0x01，反馈ID(Master ID)：0x21

连接CAN1

MIT模式

kd = 0.06 - 0.02

kp = 0.3 - 0.2

ps：
在位置偏差较大时，需要给（有方向）目标速度，否则会在靠近目标点的加速过程中突然减速；或许需要稍微建一下模？模型控制，但是不用也可以其实，别给太大阶跃目标位置也不太会超调，对目标位置插值一下

## pitch

上面电机为pitch，控制ID(Slave ID)：0x02，反馈ID(Master ID)：0x22

连接CAN2

MIT模式

kd = 0.02 - 0.01

kp = 1 - 0.2

ps：
无特殊说明，可以直接使用，pitch轻载相当于空载，非常迅速

# 控制方式

设置为MIT模式

控制方式如下：

![反馈帧格式（1）](images/README/1750989655339.png)

![反馈帧格式（2）](images/README/1750989672801.png)

![控制帧格式](images/README/image.png)

# 备注

或者直接MIT模式给Kp Kd 为0 只按照读到的角度和转速给期望力矩，当电流环去控
