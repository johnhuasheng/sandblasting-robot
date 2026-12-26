#!/bin/sh
# 用法: sh build.sh 输出exe名 源文件...
# 例:   sh build.sh test.exe SwLib.cs Test.cs
CSC=/c/Windows/Microsoft.NET/Framework64/v4.0.30319/csc.exe
SWD=/c/SW2025/SW/SOLIDWORKS/api/redist
OUT=$1; shift
cd "$(dirname "$0")"
"$CSC" -nologo -codepage:65001 -platform:x64 -out:"bin/$OUT" \
  -r:"$(cygpath -w $SWD/SolidWorks.Interop.sldworks.dll)" \
  -r:"$(cygpath -w $SWD/SolidWorks.Interop.swconst.dll)" \
  "$@" && cp -u $SWD/SolidWorks.Interop.sldworks.dll $SWD/SolidWorks.Interop.swconst.dll bin/
