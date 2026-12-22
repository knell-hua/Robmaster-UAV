#ifndef _CRC_H_
#define _CRC_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
extern uint16_t CRC_INIT;
extern uint8_t CRC8_INIT;
/**
*   @brief  计算CRC8校验和
*   @param[in] *pchMessage 数据包
*   @param[in]  dwLength   数据包的长度（减去CRC8的长度）
*   @return   数据包的校验和
*/
uint8_t Get_CRC8_Check_Sum(uint8_t *pchMessage, uint8_t dwLength, uint8_t ucCRC8);
/**
*   @brief  计算CRC16校验和
*   @param[in] *pchMessage 数据包
*   @param[in]  dwLength   数据包的长度（减去CRC16的长度）
*   @return   数据包的校验和
*/
uint16_t Get_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC);

/**
 * @brief Descriptions: CRC8 Verify function
 * @param pchMessage Data to Verify
 * @param dwLength Stream length = Data + checksum
 * @return True or False (CRC Verify Result)
 */
uint8_t Verify_CRC8_Check_Sum(uint8_t *pchMessage, uint8_t dwLength);


/**
 * @brief CRC16 Verify function
 * @param pchMessage Data to Verify
 * @param dwLength Stream length = Data + checksum
 * @return True or False (CRC Verify Result)
 */
uint16_t Verify_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

#ifdef __cplusplus
}
#endif

#endif
