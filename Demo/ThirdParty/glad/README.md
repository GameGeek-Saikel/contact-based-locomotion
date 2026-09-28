# glad

OpenGL 加载器，由 PyPI 上的 [glad](https://pypi.org/project/glad/) 0.1.36 生成（glad 的经典生成器）。

- 生成命令：`python -m glad --api gl=3.3 --profile core --reproducible --out-path <out> --generator c`
- 生成时使用的规范：glad 包内置的 `gl.xml`（`--reproducible`，不依赖网络）
- 许可证：glad 生成器与生成产物为 MIT（© 2013–2022 David Herberth）；生成产物同时包含
  Khronos 规范内容，适用 **Apache-2.0**（© 2013–2020 The Khronos Group Inc.），
  `include/KHR/khrplatform.h` 另适用 Khronos 宽松许可（MIT 式，© 2007–2016）。
  全文见同目录 `LICENSE`，摘要见仓库根的 `THIRD-PARTY-NOTICES.md`

生成产物被纳入版本控制，因此构建与 CI 都不需要 Python。
