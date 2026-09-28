# 第三方组件与许可

本项目采用 MIT 许可（见 [LICENSE](./LICENSE)）。下列第三方组件随本项目一同使用或分发，
各自的版权声明与许可文本如下。

> **结论：不存在许可证污染。** 下列组件全部为**宽松许可（permissive）**——MIT、BSD-2-Clause、
> BSD-3-Clause、Zlib、Boost 1.0、Apache-2.0、CC0。其中没有任何 copyleft 许可（GPL / LGPL /
> AGPL / SSPL），因此不会要求本项目以相同许可开源其自身代码。这些许可都要求保留版权声明与
> 许可文本，故本文件与各组件目录下的许可证文件随分发提供。
>
> **Apache-2.0 的注意点**：glad 生成的加载器同时包含 Khronos 规范内容（Apache-2.0）。该许可除
> 保留声明外还包含专利授权与「修改需声明」条款。本项目只做**生成**、不修改 glad 生成器本身，
> 生成命令与选项记录在 `Demo/ThirdParty/glad/README.md`，可完整复现。

## 组件清单

| 组件 | 版本 | 许可证 | 版权 | 用途 | 分发形式 |
|---|---|---|---|---|---|
| [OpenGL Mathematics (glm)](https://github.com/g-truc/glm) | 1.0.3 | MIT（双许可之选项） | © 2005–2026 G-Truc Creation | 向量、矩阵、四元数数学 | 配置期拉取；头文件编译进二进制 |
| [cgltf](https://github.com/jkuhlmann/cgltf) | v1.15 | MIT | © 2018–2021 Johannes Kuhlmann | glTF 2.0 解析 | 配置期拉取；编译进二进制 |
| [SDL 3](https://github.com/libsdl-org/SDL) | 3.4.16 | Zlib | © 1997–2026 Sam Lantinga | 窗口、输入、OpenGL 上下文 | 配置期拉取；静态链接进二进制 |
| [GoogleTest](https://github.com/google/googletest) | 1.18.0 | BSD-3-Clause | © 2008 Google Inc. | 单元测试 | 配置期拉取；仅测试目标，不进发布产物 |
| [stb](https://github.com/nothings/stb) | 2c980bb | MIT / Unlicense（双许可） | © 2017 Sean Barrett | PNG 编码（`stb_image_write`） | 配置期拉取；头文件编译进二进制 |
| [glad](https://github.com/Dav1dde/glad) | 0.1.36 生成 | MIT（生成器与生成产物）+ Apache-2.0（Khronos 规范内容） | © 2013–2022 David Herberth；规范部分 © 2013–2020 The Khronos Group Inc. | OpenGL 入口点加载 | **生成产物纳入版本控制**（`Demo/ThirdParty/glad/`），许可证全文见该目录 `LICENSE` |
| [khrplatform.h](https://registry.khronos.org/EGL/) | 随 glad 生成 | Khronos 宽松许可（MIT 式） | © 2007–2016 The Khronos Group Inc. | EGL / GL 平台类型定义 | 生成产物纳入版本控制（`Demo/ThirdParty/glad/include/KHR/khrplatform.h`），完整声明在该文件头内 |
| [Dear ImGui](https://github.com/ocornut/imgui) | v1.92.9b | MIT | © 2014–2025 Omar Cornut | 调试 HUD | 配置期拉取；编译进二进制 |
| [Universal Animation Library](https://quaternius.com) | — | CC0 1.0 | Quaternius | 角色模型与 43 条动画 | 随仓库分发（`Demo/Assets/`） |
| [CNL（Compositional Numeric Library）](https://github.com/johnmcfarlane/cnl) | 7b6172f | Boost Software License 1.0 | © John McFarlane | 内核的定标整数与量化算术 | **源码纳入版本控制**（`ThirdParty/cnl/`） |
| [xxHash](https://github.com/Cyan4973/xxHash) | 0.8.4（680bf46） | BSD-2-Clause | © 2012–2021 Yann Collet | 内核的稳定状态哈希（XXH64） | **源码纳入版本控制**（`ThirdParty/xxHash/`） |

## 需要留意的几点

1. **glm 为双许可**（Happy Bunny License 或 MIT）。本项目选择 **MIT** 分支；Happy Bunny 中
   关于军事用途的表述属请求性质，选择 MIT 时不受其约束。
2. **BSD-3-Clause（GoogleTest）的「禁止背书」条款**：不得以 Google 的名义为本项目做推广。
3. **Zlib（SDL 3）**：若分发**修改过的** SDL 3，必须标明已修改且不得冒充官方版本。
   本项目未修改 SDL 3，分发的即为官方上游版本。
4. **CC0 1.0（Universal Animation Library）**：属公共领域奉献，法律上无需署名；
   本项目仍志愿署名作者 Quaternius。
5. **stb 为 MIT / Unlicense 双许可**：本项目选择 **MIT** 分支以与其他依赖保持一致。
6. **glad 的生成产物已纳入版本控制**（`Demo/ThirdParty/glad/`），因此构建与 CI 不需要 Python。
   生成命令记录在 `Demo/ThirdParty/glad/README.md`，可复现。
7. **CNL 与 xxHash 的源码同样纳入版本控制**（`ThirdParty/cnl/`、`ThirdParty/xxHash/`），
   因此内核构建与 CI 完全不需要联网。两者的许可全文随源码分发：
   `ThirdParty/cnl/LICENSE_1_0.txt`（Boost 1.0）与 `ThirdParty/xxHash/LICENSE.txt`（BSD-2-Clause）。
8. **Boost Software License 1.0 不要求把许可全文复制到二进制分发物中**，但要求保留版权与许可声明；
   `ThirdParty/` 下的许可文件即满足该要求。BSD-2-Clause 同理。

## 许可证全文

### MIT —— glm

Copyright (c) 2005 - G-Truc Creation

Copyright (c) 2005 - G-Truc Creation

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.

### MIT —— cgltf

Copyright (c) 2018-2021 Johannes Kuhlmann

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

### Zlib —— SDL 3

Copyright (C) 1997-2026 Sam Lantinga <slouken@libsdl.org>
  
This software is provided 'as-is', without any express or implied
warranty.  In no event will the authors be held liable for any damages
arising from the use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:
  
1. The origin of this software must not be misrepresented; you must not
   claim that you wrote the original software. If you use this software
   in a product, an acknowledgment in the product documentation would be
   appreciated but is not required. 
2. Altered source versions must be plainly marked as such, and must not be
   misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.

### BSD-3-Clause —— GoogleTest

Copyright 2008, Google Inc.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are
met:

    * Redistributions of source code must retain the above copyright
notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above
copyright notice, this list of conditions and the following disclaimer
in the documentation and/or other materials provided with the
distribution.
    * Neither the name of Google Inc. nor the names of its
contributors may be used to endorse or promote products derived from
this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

### MIT —— Dear ImGui

The MIT License (MIT)

Copyright (c) 2014-2026 Omar Cornut

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

### MIT / Unlicense —— stb

This software is available under 2 licenses -- choose whichever you prefer.
------------------------------------------------------------------------------
ALTERNATIVE A - MIT License
Copyright (c) 2017 Sean Barrett
Permission is hereby granted, free of charge, to any person obtaining a copy of
this software and associated documentation files (the "Software"), to deal in
the Software without restriction, including without limitation the rights to
use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies
of the Software, and to permit persons to whom the Software is furnished to do
so, subject to the following conditions:
The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.
THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
------------------------------------------------------------------------------
ALTERNATIVE B - Public Domain (www.unlicense.org)
This is free and unencumbered software released into the public domain.
Anyone is free to copy, modify, publish, use, compile, sell, or distribute this
software, either in source code form or as a compiled binary, for any purpose,
commercial or non-commercial, and by any means.
In jurisdictions that recognize copyright laws, the author or authors of this
software dedicate any and all copyright interest in the software to the public
domain. We make this dedication for the benefit of the public at large and to
the detriment of our heirs and successors. We intend this dedication to be an
overt act of relinquishment in perpetuity of all present and future rights to
this software under copyright law.
THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

### MIT + Apache-2.0 + Khronos 宽松许可 —— glad（生成器与生成产物）

glad 的官方 `LICENSE` 分三段，全文逐字保存在 [`Demo/ThirdParty/glad/LICENSE`](./Demo/ThirdParty/glad/LICENSE)：

1. **glad 源码：MIT** —— Copyright (c) 2013-2022 David Herberth；
2. **Khronos 规范：Apache License 2.0** —— Copyright (c) 2013-2020 The Khronos Group Inc.；
   全文同时可从 <https://www.apache.org/licenses/LICENSE-2.0> 获取；
3. **EGL 规范与相关头文件（含 `khrplatform.h`）：Khronos 宽松许可（MIT 式）** ——
   Copyright (c) 2007-2016 The Khronos Group Inc.

生成产物的文件头保留生成器信息；`khrplatform.h` 文件头内保留第 3 段的完整声明。

### CC0 1.0 Universal —— Universal Animation Library

Creative Commons Legal Code

CC0 1.0 Universal

    CREATIVE COMMONS CORPORATION IS NOT A LAW FIRM AND DOES NOT PROVIDE
    LEGAL SERVICES. COPYING, DISTRIBUTING, OR OTHERWISE USING THIS WORK
    DOES NOT CREATE AN ATTORNEY-CLIENT RELATIONSHIP.

Statement of Purpose

The laws of most jurisdictions throughout the world automatically confer
exclusive Copyright and Related Rights (defined below) upon the creator and
subsequent owner(s) of an original work of authorship and/or a database.

Certain owners wish to permanently relinquish those rights to a Work for the
purpose of contributing to a commons of creative, cultural and scientific
works ("Commons") that the public can reliably and without fear of later
claims of infringement build upon, modify, incorporate in other works, reuse
and redistribute as freely as possible in any form whatsoever and for any
purposes, including without limitation commercial purposes.

To the greatest extent permitted by, but not in contravention of, applicable
law, Affirmer hereby overtly, fully, permanently, irrevocably and
unconditionally waives, abandons, and surrenders all of Affirmer's Copyright
and Related Rights and associated claims and causes of action, whether now
known or unknown, in the Work.

完整法律文本见 <https://creativecommons.org/publicdomain/zero/1.0/legalcode>。

---
