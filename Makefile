# LuxBot ROS 2 Colcon Build Wrapper
# 默认将编译产物 (build/install/log) 输出到当前项目根目录，可通过 WS_BASE=~/lux_ws 覆盖。

WS_BASE ?= $(CURDIR)
SRC_DIR ?= $(CURDIR)/src

.PHONY: build build-pkg clean test list

build:
	mkdir -p $(WS_BASE)
	colcon --log-base $(WS_BASE)/log build \
		--base-paths $(SRC_DIR) \
		--build-base $(WS_BASE)/build \
		--install-base $(WS_BASE)/install \
		--symlink-install \
		--cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# 用法: make build-pkg PKG=lux_localization
build-pkg:
	@if [ -z "$(PKG)" ]; then echo "请指定 PKG，例如: make build-pkg PKG=lux_localization"; exit 1; fi
	mkdir -p $(WS_BASE)
	colcon --log-base $(WS_BASE)/log build \
		--base-paths $(SRC_DIR) \
		--build-base $(WS_BASE)/build \
		--install-base $(WS_BASE)/install \
		--symlink-install \
		--packages-select $(PKG) \
		--cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

test:
	colcon --log-base $(WS_BASE)/log test \
		--base-paths $(SRC_DIR) \
		--build-base $(WS_BASE)/build \
		--install-base $(WS_BASE)/install

clean:
	rm -rf $(WS_BASE)/build $(WS_BASE)/install $(WS_BASE)/log

list:
	colcon list --base-paths $(SRC_DIR)
