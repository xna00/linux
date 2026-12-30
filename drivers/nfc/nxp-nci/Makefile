# SPDX-License-Identifier: GPL-2.0-only
#
# Makefile for NXP-NCI NFC driver
#

# crux: 运行内核 CONFIG_STACKPROTECTOR_PER_TASK（arm64 sysreg 金丝雀），无全局
# __stack_chk_guard；交叉编译时模块若未带 -mstack-protector-guard=sysreg 会引用
# 不存在的全局符号而加载失败。此模块直接关栈保护，避免该符号依赖。
ccflags-y += -fno-stack-protector

nxp-nci-objs = core.o firmware.o
nxp-nci_i2c-objs = i2c.o

obj-$(CONFIG_NFC_NXP_NCI) += nxp-nci.o
obj-$(CONFIG_NFC_NXP_NCI_I2C) += nxp-nci_i2c.o
