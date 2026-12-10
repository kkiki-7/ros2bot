# Sanitizer 验证

**状态：BLOCKED / NOT_RUN。** 本轮没有 ASan、UBSan 或其他 Sanitizer 的通过结果。

DEV-ENV-A 已用 CLion MinGW GCC 13.1.0 做过运行库链接探测：链接器报告 `cannot find -lasan` 和 `cannot find -lubsan`。当时所有 Sanitizer 标志均从执行测试的实际命令中移除，因此 153 组测试均为普通未插桩测试。当前常见 Clang 路径不存在；DEV-ENV-A 也未发现可用 MSVC sanitizer 工具链。

没有重新运行普通测试伪装成 Sanitizer，也没有下载新工具链。本项后续解阻需提供带 ASan/UBSan runtime 的独立 C++ 工具链，记录真实编译/链接参数，并用故障注入确认运行时确实加载。
