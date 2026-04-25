/**
 * @file    board_config.c
 * @brief   AWR6843AOP EVM 보드 설정 (Pinmux, 클럭 등)
 *
 * 핀 매핑 (mmWave SDK 03.06.02.00 pinmux_xwr68xx.h 기준):
 *   MSS UARTA TX : PINH14_PADAK (function 2)
 *   MSS UARTA RX : PINF14_PADAJ (function 2)
 *   GPIO_2 (LED) : PINK13_PADAZ (function 1)
 *   GPIO_3 (LED) : PINE13_PADAF (function 0)
 *
 * EVM 보드 리비전에 따라 핀 매핑이 다를 수 있음
 */

#include <ti/drivers/pinmux/pinmux.h>
#include <ti/common/sys_common.h>
#include <ti/drivers/soc/soc.h>

void Pinmux_config(void)
{
    /* ── MSS UARTA TX (PINH14, PADAK, function 2) ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINH14_PADAK,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINH14_PADAK,
                       SOC_XWR68XX_PINH14_PADAK_MSS_UARTA_TX);

    /* ── MSS UARTA RX (PINF14, PADAJ, function 2) ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINF14_PADAJ,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINF14_PADAJ,
                       SOC_XWR68XX_PINF14_PADAJ_MSS_UARTA_RX);

    /* ── GPIO_2 : Green LED (PINK13, PADAZ, function 1) ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINK13_PADAZ,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINK13_PADAZ,
                       SOC_XWR68XX_PINK13_PADAZ_GPIO_2);

    /* ── GPIO_3 : Red LED (PINE13, PADAF, function 0) ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINE13_PADAF,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINE13_PADAF,
                       SOC_XWR68XX_PINE13_PADAF_GPIO_3);
}
