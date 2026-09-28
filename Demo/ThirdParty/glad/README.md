# glad

OpenGL 加载器，由 PyPI 上的 [glad](https://pypi.org/project/glad/) 0.1.36 生成（glad 的经典生成器）。

- 生成命令：`python -m glad --api gl=3.3 --profile core --reproducible --out-path <out> --generator c`
- 生成时使用的规范：glad 包内置的 `gl.xml`（`--reproducible`，不依赖网络）
- 许可证：MIT（生成器）/ 生成产物由本项目按 MIT 分发；完整声明见仓库根的 `THIRD-PARTY-NOTICES.md`

生成产物被纳入版本控制，因此构建与 CI 都不需要 Python。
