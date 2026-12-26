MTS 地图模块

自动从已知自由栅格提取保留连通性的拓扑图，将人工地图坐标语义、入口及静态对象绑定到二维图/PCD版本。提供路线、关系、位置与邻接查询，支持入口封闭与旧计划失效，不发布运动命令。

完整使用与验证说明见项目 `docs/MTS_MAP.md`。

`mts_map_node` 可通过 `enable_online_semantics` 接收 RGB-D 观测，发布动态图边、
目标与危险区。可选 `mts_navigation_gateway` 在 `/mts/navigate_to_pose` 提供
客户端预检/执行校验，并转发到 Nav2 后端；它与只发布知识的地图节点分开。
失火厂房完整入口及实测见 `docs/MTS_ONLINE_FACTORY.md`。
