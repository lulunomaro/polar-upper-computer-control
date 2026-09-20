# 调参时注入的测试信号（由 sentry_tuner 发布，控制器订阅）
#
# 只在 loop 匹配自己的环、且 enable=true 时生效，
# 平时 enable=false，不影响正常控制。

std_msgs/Header header

string  loop        # 目标环名，见 LoopResponse.msg 的约定
float32 signal      # 注入值（单位随环而定）
bool    enable      # 总开关