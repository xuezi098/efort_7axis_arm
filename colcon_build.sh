#!/bin/bash

# 默认配置
CLEAN=false
BUILD_TYPE="debug"
UPDATE_ENV=false
PACKAGES=""

# 解析参数
while getopts ":crep:" opt; do
  case $opt in
    c)
      CLEAN=true
      ;;
    r)
      BUILD_TYPE="release"
      ;;
    e)
      UPDATE_ENV=true
      ;;
    p)
      PACKAGES="$OPTARG"
      # 将逗号替换为空格，支持 -p pkg1,pkg2 和 -p "pkg1 pkg2" 两种写法
      PACKAGES="${PACKAGES//,/ }"
      ;;
    \?)
      echo "无效选项: -$OPTARG" >&2
      exit 1
      ;;
  esac
done

# 如果带-c参数，执行清理
if [ "$CLEAN" = true ]; then
  # 始终删除 log 文件夹
  rm -rf ./log
  
  if [ -n "$PACKAGES" ]; then
    # 有 -p 参数，只删除对应的包
    for pkg in $PACKAGES; do
      echo "Cleaning package: $pkg"
      rm -rf "./build/$pkg"
      rm -rf "./install/$pkg"
    done
  else
    # 没有 -p 参数，删除整个 build 和 install
    echo "Clearing all build directories..."
    rm -rf ./build
    rm -rf ./install
  fi
fi

# 备份CMakeLists.txt，异常时自动恢复
if [ -f CMakeLists.txt ]; then
  mv CMakeLists.txt CMakeLists.txt.bak
  trap 'mv CMakeLists.txt.bak CMakeLists.txt 2>/dev/null' EXIT
fi

# 根据构建类型设置mixin参数
MIXIN_ARG=""
SYMLINK_ARG=""
if [ "$BUILD_TYPE" = "release" ]; then
  echo "Using Release build"
  MIXIN_ARG="--mixin release"
else
  echo "Using Debug build"
  MIXIN_ARG="--mixin debug"
  SYMLINK_ARG="--symlink-install"
fi

# 构建包选择参数
PACKAGE_ARG=""
if [ -n "$PACKAGES" ]; then
  PACKAGE_ARG="--packages-select $PACKAGES"
  echo "Building packages: $PACKAGES"
else
  echo "Building all packages"
fi

colcon --log-level info \
  build \
  --event-handlers console_direct+ \
  --parallel-workers 16 \
  $SYMLINK_ARG \
  $PACKAGE_ARG \
  --cmake-args \
  -Wno-dev \
  -DBUILD_EXE=ON \
  -DBUILD_TESTING=OFF \
  -DCMAKE_BUILD_TYPE=$BUILD_TYPE \

echo "Build finished"

# -e 选项：将install下各包的lib路径写入.env的LD_LIBRARY_PATH
if [ "$UPDATE_ENV" = true ]; then
  ENV_FILE=".env"

  # .env不存在则创建并写入默认内容
  if [ ! -f "$ENV_FILE" ]; then
    ROS_DOMAIN_ID_VAL="1"
    if [ -f "env.sh" ]; then
      ROS_DOMAIN_ID_VAL=$(grep -oP 'export\s+ROS_DOMAIN_ID=\K[0-9]+' "env.sh" || echo "1")
    fi
    cat > "$ENV_FILE" << EOF
PYTHONUNBUFFERED=1
ROS_DOMAIN_ID=${ROS_DOMAIN_ID_VAL}
AMENT_PREFIX_PATH=/opt/ros/humble
LD_LIBRARY_PATH=/opt/ros/humble/lib:\$LD_LIBRARY_PATH
EOF
    echo "已创建 $ENV_FILE"
  fi

  # 收集install下所有lib目录
  LIB_PATHS=""
  for lib_dir in ./install/*/lib; do
    if [ -d "$lib_dir" ]; then
      abs_path=$(cd "$lib_dir" && pwd)
      if [ -z "$LIB_PATHS" ]; then
        LIB_PATHS="$abs_path"
      else
        LIB_PATHS="$LIB_PATHS:$abs_path"
      fi
    fi
  done

  if [ -z "$LIB_PATHS" ]; then
    echo "警告: install下未找到lib目录，请先编译" >&2
  else
    # 提取现有LD_LIBRARY_PATH的基值
    OLD_LINE=$(grep '^LD_LIBRARY_PATH=' "$ENV_FILE" | head -1)
    OLD_BASE=$(echo "$OLD_LINE" | sed 's/^LD_LIBRARY_PATH=//' | sed 's/:\$LD_LIBRARY_PATH$//')

    if [ -n "$OLD_BASE" ]; then
      NEW_LINE="LD_LIBRARY_PATH=${LIB_PATHS}:${OLD_BASE}:\$LD_LIBRARY_PATH"
    else
      NEW_LINE="LD_LIBRARY_PATH=${LIB_PATHS}:\$LD_LIBRARY_PATH"
    fi

    sed -i "s|^LD_LIBRARY_PATH=.*|${NEW_LINE}|" "$ENV_FILE"

    echo "已更新 $ENV_FILE 中的 LD_LIBRARY_PATH:"
    echo "  $NEW_LINE"
  fi

  # 收集install下所有功能包路径，写入AMENT_PREFIX_PATH
  AMENT_PATHS=""
  for pkg_dir in ./install/*/; do
    if [ -d "$pkg_dir" ]; then
      abs_path=$(cd "$pkg_dir" && pwd)
      if [ -z "$AMENT_PATHS" ]; then
        AMENT_PATHS="$abs_path"
      else
        AMENT_PATHS="$AMENT_PATHS:$abs_path"
      fi
    fi
  done

  if [ -n "$AMENT_PATHS" ]; then
    OLD_LINE=$(grep '^AMENT_PREFIX_PATH=' "$ENV_FILE" | head -1)
    OLD_BASE=$(echo "$OLD_LINE" | sed 's/^AMENT_PREFIX_PATH=//' | sed 's/:\$AMENT_PREFIX_PATH$//')

    if [ -n "$OLD_BASE" ]; then
      NEW_LINE="AMENT_PREFIX_PATH=${AMENT_PATHS}:${OLD_BASE}:\$AMENT_PREFIX_PATH"
    else
      NEW_LINE="AMENT_PREFIX_PATH=${AMENT_PATHS}:\$AMENT_PREFIX_PATH"
    fi

    sed -i "s|^AMENT_PREFIX_PATH=.*|${NEW_LINE}|" "$ENV_FILE"

    echo "已更新 $ENV_FILE 中的 AMENT_PREFIX_PATH:"
    echo "  $NEW_LINE"
  fi
fi

echo "Done"