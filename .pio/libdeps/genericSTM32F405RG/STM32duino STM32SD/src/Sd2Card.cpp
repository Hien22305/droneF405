/**
  ******************************************************************************
  * @file    Sd2Card.cpp
  * @author  Frederic Pillon <frederic.pillon@st.com> for STMicroelectronics
  * @date    2017
  * @brief
 ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT(c) 2017 STMicroelectronics</center></h2>
  *
  * Redistribution and use in source and binary forms, with or without modification,
  * are permitted provided that the following conditions are met:
  *   1. Redistributions of source code must retain the above copyright notice,
  *      this list of conditions and the following disclaimer.
  *   2. Redistributions in binary form must reproduce the above copyright notice,
  *      this list of conditions and the following disclaimer in the documentation
  *      and/or other materials provided with the distribution.
  *   3. Neither the name of STMicroelectronics nor the names of its contributors
  *      may be used to endorse or promote products derived from this software
  *      without specific prior written permission.
  *
  * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
  * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
  * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
  * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
  * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
  * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
  * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
  * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */

#include <Arduino.h>
#include "Sd2Card.h"
extern "C" {
    extern volatile uint32_t sd_debug_stage;
    extern volatile uint32_t sd_debug_error;
    extern volatile uint32_t sd_debug_wide_error;
    extern volatile uint32_t sd_debug_instance_ok;
}

/**
  * @brief  Default constructor. Use default pins definition.
  */
Sd2Card::Sd2Card()
{
  setDx(SDX_D0, SDX_D1, SDX_D2, SDX_D3);
  setCK(SDX_CK);
  setCMD(SDX_CMD);
#if defined(SDMMC1) || defined(SDMMC2)
  setCKIN(SDX_CKIN);
  setCDIR(SDX_CDIR);
  setDxDIR(SDX_D0DIR, SDX_D123DIR);
#endif
}

bool Sd2Card::init(uint32_t detect, uint32_t level)
{
    bool status = true;

    Serial.println("[SD] Sd2Card::init");

    if (detect != SD_DETECT_NONE) {
        PinName p = digitalPinToPinName(detect);

        if ((p == NC) ||
            BSP_SD_DetectPin(p, level) != MSD_OK) {
            Serial.println("[SD] FAIL: detect pin");
            status = false;
        }
    }

#if defined(USE_SD_TRANSCEIVER) && (USE_SD_TRANSCEIVER != 0U)
    if (status == true) {
        PinName sd_en = digitalPinToPinName(SD_TRANSCEIVER_EN);
        PinName sd_sel = digitalPinToPinName(SD_TRANSCEIVER_SEL);

        if (BSP_SD_TransceiverPin(
                set_GPIO_Port_Clock(STM_PORT(sd_en)),
                STM_LL_GPIO_PIN(sd_en),
                set_GPIO_Port_Clock(STM_PORT(sd_sel)),
                STM_LL_GPIO_PIN(sd_sel)) == MSD_ERROR) {
            Serial.println("[SD] FAIL: transceiver");
            status = false;
        }
    }
#endif

    if (status == true) {
        Serial.println("[SD] Calling BSP_SD_Init");

        if (BSP_SD_Init() == MSD_OK) {
            Serial.println("[SD] BSP_SD_Init OK");
            Serial.println("[SD] Calling BSP_SD_GetCardInfo");

            status = BSP_SD_GetCardInfo(&_SdCardInfo);

            if (status != MSD_OK) {
                Serial.println("[SD] FAIL: GetCardInfo");
            } else {
                Serial.println("[SD] GetCardInfo OK");
            }
        } else {
            Serial.println("[SD] FAIL: BSP_SD_Init");
            Serial.print("[SD] stage=");
            Serial.println(sd_debug_stage);

            Serial.print("[SD] instance_ok=");
            Serial.println(sd_debug_instance_ok);

            Serial.print("[SD] HAL error=0x");
            Serial.println(sd_debug_error, HEX);

            Serial.print("[SD] WIDE error=0x");
            Serial.println(sd_debug_wide_error, HEX);
            status = false;
        }
    }

    return status;
}

bool Sd2Card::deinit(void)
{
  return (BSP_SD_DeInit() == MSD_OK) ? true : false;
}

uint8_t Sd2Card::type(void) const
{
  uint8_t cardType = SD_CARD_TYPE_UNK;
  switch (_SdCardInfo.CardType) {
    case CARD_SDSC:
      switch (_SdCardInfo.CardVersion) {
        case CARD_V1_X:
          cardType = SD_CARD_TYPE_SD1;
          break;
        case CARD_V2_X:
          cardType = SD_CARD_TYPE_SD2;
          break;
        default:
          cardType = SD_CARD_TYPE_UNK;
      }
      break;
    case CARD_SDHC_SDXC:
      cardType = SD_CARD_TYPE_SDHC;
      break;
    case CARD_SECURED:
      cardType = SD_CARD_TYPE_SECURED;
      break;
    default:
      cardType = SD_CARD_TYPE_UNK;
  }
  return cardType;
}
