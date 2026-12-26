@echo off
echo ============================================
echo   闸门喷砂机器人 仿真环境安装
echo   需要先装好 Python（python.org，安装时勾选 Add python.exe to PATH）
echo ============================================
cd /d "%~dp0"
python --version
if errorlevel 1 (
  echo 没有找到 Python，请先安装 Python 3.11 或更新版本，安装时勾选 Add python.exe to PATH。
  pause
  exit /b 1
)
echo 正在安装 Python 库（使用清华镜像，国内下载更快）……
python -m pip install --upgrade pip -i https://pypi.tuna.tsinghua.edu.cn/simple
python -m pip install -r requirements.txt -i https://pypi.tuna.tsinghua.edu.cn/simple
if errorlevel 1 (
  echo 安装失败，请检查网络后重试。
  pause
  exit /b 1
)
echo.
echo 检查安装结果：
python -c "import numpy, scipy, matplotlib, PIL, mujoco, gmsh, pyamg; print('全部库已安装：mujoco', mujoco.__version__, ' gmsh', gmsh.__version__)"
where ffmpeg >nul 2>nul && (echo 已找到 ffmpeg) || (echo 提示：没有找到 ffmpeg，只有重新生成三维视频时才需要，见安装说明。)
echo.
echo 安装完成。可以试运行：python 仿真验证\动力学仿真\run_scenarios.py dual S1
pause
