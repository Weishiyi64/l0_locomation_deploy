# luvbot_hardware_interfaces/msg/OtaStatus.msg
# OTA 升级状态
#
# 发布者：设备端 OTA 执行程序（Node: ota_node，Namespace: /system/ota）
# 话题：/system/ota/status
# QoS：reliable + transient_local，depth 1（后加入的订阅者也能拿到最后一帧）
# 判定必须用 stage / error_code；message 只用于诊断展示，不要解析文本。

std_msgs/Header header          # header.stamp = 本状态产生时刻

string task_id                  # 一次升级尝试的唯一 ID（服务器 taskId）

uint8 TYPE_UNKNOWN=0
uint8 TYPE_FULL=1
uint8 TYPE_PARTIAL=2
uint8 upgrade_type

uint8 STAGE_IDLE=0
uint8 STAGE_DOWNLOADING=1
uint8 STAGE_VERIFYING=2
uint8 STAGE_PREPARING=3
uint8 STAGE_INSTALLING=4
uint8 STAGE_SWITCHING=5
uint8 STAGE_REBOOT_REQUIRED=6
uint8 STAGE_BOOT_CHECKING=7
uint8 STAGE_SUCCESS=8
uint8 STAGE_FAILED=9
uint8 stage

uint8 ERROR_NONE=0
uint8 ERROR_DOWNLOAD_FAILED=1
uint8 ERROR_CHECKSUM_MISMATCH=2
uint8 ERROR_NO_SPACE=3
uint8 ERROR_TARGET_NOT_MOUNTED=4
uint8 ERROR_INSTALL_FAILED=5
uint8 ERROR_SWITCH_SLOT_FAILED=6
uint8 ERROR_BOOT_CHECK_FAILED=7
uint8 ERROR_ROLLED_BACK=8
uint8 ERROR_BUSY=9
uint8 ERROR_BAD_REQUEST=10
uint8 ERROR_UNKNOWN=255
uint8 error_code

uint8 progress                  # 0-100
int32 eta_sec                   # 预计剩余秒数（到本次升级终态：最后一帧 success/failed/reboot_required）
                                # 下载按实测速率算，其余按经验速率估算；-1=未知
uint32 download_bps             # 实测下载速率（字节/秒，仅 STAGE_DOWNLOADING 有效；0=未知）
string message                  # 诊断文本
string version_from
string version_to
string slot_from                # "a" 或 "b"
string slot_to                  # "a" 或 "b"
builtin_interfaces/Time started_at
builtin_interfaces/Time finished_at   # 未结束为 0
