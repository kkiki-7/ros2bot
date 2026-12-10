# 工作空间与 install 审计

- ROS 发行版：Lyrical。
- 源工作空间：`/home/kiki/fishbot_ws/src`。
- 安装空间：`/home/kiki/fishbot_ws/install`。
- shell 使用：`/opt/ros/lyrical/setup.bash` 后 `fishbot_ws/install/setup.bash`。
- 没有发现第二个 `fishbot_description` 包。
- `readlink -f` 显示 install 的 launch、URDF、broadcaster 指向当前 source 文件。
- source/install SHA256 一致：launch `5605879e...3EF8BB8A`，URDF `136BF189...8B404F6F`。
- 本轮没有清理工作空间，也没有重新构建。
