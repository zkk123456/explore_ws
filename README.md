## 编译方式
    colcon build --merge-install --cmake-args -DCMAKE_VERBOSE_MAKEFILE:BOOL=ON --packages-select explore_ros2

## 对外接口
    action : /explore_action
    action格式：

```
# Request 内容：start，pause，resume
string explore_cmd
---
# Result 内容：success，failed，收到success后，需要终止自主探索程序
string explore_result
---
# Feedback 
float32 used_time
```