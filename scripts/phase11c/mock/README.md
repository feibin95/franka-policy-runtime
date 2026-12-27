# 阶段 11C 独立七关节控制器验收

在工作区根目录执行。先由 11C.2 生成 `artifacts/phase11c/kin-5mm.json`。

```bash
pixi run --as-is python scripts/phase11c/mock/environment.py > artifacts/phase11c/mock-environment.log
ROS_DOMAIN_ID=141 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST pixi run --as-is python scripts/phase11c/mock/verify.py artifacts/phase11c/kin-5mm.json artifacts/phase11c/mock-acceptance.json
pixi run --as-is ctest --test-dir build/single_axis_control --output-on-failure
pixi run --as-is bash -c 'source install/setup.bash && python scripts/verify_integrated_robot.py --system0 ros2_control --controller jtc_effort --plant simple --delay 100 --domain 142 --output artifacts/phase11c/mock-single-axis.json'
```

验收脚本在 `/phase11c_mock` 内启动状态发布器、控制管理器、关节状态广播器和 JTC。脚本自身发布每拍增加 10 ms 的隔离仿真钟。依次执行三条 `ros2 control` 清单命令，将结果保存在 `mock-acceptance.cli.log`，进程输出保存在 `mock-acceptance.manager.log`。测试退出时清理临时参数文件并终止进程。

首次目标来自初态 0 的 +5 mm 诊断轨迹。此后使用同一关节位移构造四组交替目标，以 50 ms 的仿真时间间隔发布 200 ms 的轨迹，读取 JTC 输出方向来判断下一条命令何时生效。最后发送一条保持当前角度的轨迹，跨过旧轨迹的结束时刻后检查关节反馈。夹爪由场景单独处理。GenericSystem 仅用于七关节接口和时序验收。
