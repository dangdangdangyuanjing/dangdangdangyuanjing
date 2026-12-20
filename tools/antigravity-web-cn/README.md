# Antigravity 网页版中文汉化套件 (Chrome / Edge 扩展 + 油猴脚本)

专为 **Google Antigravity 网页版工作台**（`https://antigravity.google.com/`）打包的中文汉化套件，基于开源项目 [qqxpee/antigravity2-cn](https://github.com/qqxpee/antigravity2-cn)（MIT License）的 6,600+ 条简体/繁体中文词库与物理隔离 DOM 引擎构建：

- **0 秒免刷新三语切换**：支持 `简体中文` / `繁體中文` / `English (原版)` 实时热切，无需刷新网页。
- **代码与对话零误伤**：严格保护代码块（`<code>` / `<pre>` / 编辑器）、集成终端、模型名称与 AI 聊天正文，只汉化界面菜单、侧边栏、设置页与悬浮提示。
- **不干扰官方文档站**：自动跳过 `antigravity.google/docs` 等已有官方中文的静态文档页面。

---

## 方式一：Chrome / Edge 浏览器扩展（推荐，无需装油猴，15 秒完成）

1. 下载本目录下的 **[`antigravity-web-cn-extension.zip`](./antigravity-web-cn-extension.zip)** 到电脑任意固定文件夹，**右键解压**（解压后会看到 `antigravity-web-cn-extension` 文件夹，里面有 `manifest.json`）。
2. 打开你正在使用的浏览器扩展管理页：
   - **Edge 浏览器**：在地址栏输入 `edge://extensions` 回车，打开左侧或右上角的 **「开发人员模式」**。
   - **Chrome 浏览器**：在地址栏输入 `chrome://extensions` 回车，打开右上角的 **「开发者模式」**。
3. 点击左上角 **「加载解压缩的扩展」**（Load unpacked），选中刚才解压出来的 **`antigravity-web-cn-extension`** 文件夹（也可以直接把该文件夹拖进扩展管理页面）。
4. 切回你的 Antigravity 网页版标签页，**刷新一次页面**即刻变为全中文！后续点击浏览器右上角扩展栏的 **「文」字图标**，即可 0 秒免刷新切换简/繁/英文。

---

## 方式二：Tampermonkey（篡改猴 / 暴力猴 / 脚本猫）一键安装

如果你浏览器里已经装了 **Tampermonkey（油猴）** 扩展：

1. 直接点击打开 **[`antigravity-web-cn.user.js` 的 Raw 原始链接](https://raw.githubusercontent.com/dangdangdangyuanjing/dangdangdangyuanjing/main/tools/antigravity-web-cn/antigravity-web-cn.user.js)**。
2. 油猴会自动弹出脚本安装界面，点击 **「安装 (Install)」**。
3. 刷新 Antigravity 网页版即可生效（点击浏览器油猴图标可在菜单中 0 秒切换简/繁/英文）。
