/**
 * @file    version.h
 * @brief   固件版本、构建标识与参数布局版本（日志头/启动自检统一来源）
 * @layer   config
 *
 * 约定：
 *   - 手工维护，与 git 提交/tag 对应；一次实验只改一个变量并在 BUILD_ID 留痕；
 *   - PARAM_VERSION 随 Param_t 字段/含义变化递增（当前为 P0 参数布局 v2）；
 *   - 所有字段均为编译期常量，无浮点、无动态内存。
 */

#ifndef VERSION_H
#define VERSION_H

#define FW_VERSION_MAJOR   0u
#define FW_VERSION_MINOR   5u
#define FW_VERSION_PATCH   0u
/* 打包编码每段 4 bit（minor/patch 超过 15 会混叠，编译期拦截） */
#if (FW_VERSION_MAJOR > 15) || (FW_VERSION_MINOR > 15) || (FW_VERSION_PATCH > 15)
#error "FW_VERSION_* must fit in 4 bits"
#endif
#define FW_VERSION_CODE    ((FW_VERSION_MAJOR << 8) | (FW_VERSION_MINOR << 4) | FW_VERSION_PATCH)

/* BUILD_ID 写入日志头固定 16B 槽（最多 15 字符 + NUL；超长编译期拦截） */
#define BUILD_ID_MAX_BYTES 15u
#define BUILD_ID           "p1-20261231"

#define PARAM_VERSION      2u

#endif /* VERSION_H */
