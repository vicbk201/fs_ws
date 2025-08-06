笔记本电脑的ip需设置为192.168.137.100， 子网掩码 255.255.255.0， 默认网关192.168.137.1
3、在fs_ws文件夹下打开终端，执行 colcon build ，执行 source install/setup.bash, 执行ros2 run fs_points fs_points_node 
rviz显示点云：
       rviz里Displays下Global Options的Fixed Frame输入"map"，Displays点击add，切换到"By topic"，选择"/points"下的"PointCloud2",点击"OK"
       
                                        
