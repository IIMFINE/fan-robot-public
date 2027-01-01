使用docker来进行train，eval，replay，test
使用openscad导出stl模型的时候，使用--export-format stl来进行导出
记得，在本项目中，fan_robot 的跨进程通信之前，要在fan_robot_msg中定义消息协议。然后fan_robot_idl解析消息协议，通过zenoh 来进行通信
