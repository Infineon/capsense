/***************************************************************************//**
* \file cy_capsense_gesture_lib.h
* \version 11.20.0
*
* \brief
* Provides the gesture interface.
*
********************************************************************************
* \copyright
* (c) 2018-2026, Infineon Technologies AG, or an affiliate of Infineon
* Technologies AG. All rights reserved.
* This software, associated documentation and materials ("Software") is
* owned by Infineon Technologies AG or one of its affiliates ("Infineon")
* and is protected by and subject to worldwide patent protection, worldwide
* copyright laws, and international treaty provisions. Therefore, you may use
* this Software only as provided in the license agreement accompanying the
* software package from which you obtained this Software. If no license
* agreement applies, then any use, reproduction, modification, translation, or
* compilation of this Software is prohibited without the express written
* permission of Infineon.
*
* Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE
* IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
* INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF
* THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A
* SPECIFIC USE/PURPOSE OR MERCHANTABILITY.
* Infineon reserves the right to make changes to the Software without notice.
* You are responsible for properly designing, programming, and testing the
* functionality and safety of your intended application of the Software, as
* well as complying with any legal requirements related to its use. Infineon
* does not guarantee that the Software will be free from intrusion, data theft
* or loss, or other breaches ("Security Breaches"), and Infineon shall have
* no liability arising out of any Security Breaches. Unless otherwise
* explicitly approved by Infineon, the Software may not be used in any
* application where a failure of the Product or any consequences of the use
* thereof can reasonably be expected to result in personal injury.
*******************************************************************************/


#ifndef CY_CAPSENSE_GESTURE_LIB_H
#define CY_CAPSENSE_GESTURE_LIB_H

#include <stdint.h>

#if defined(__cplusplus)
extern "C" {
#endif


/******************************************************************************/
/** \addtogroup group_capsense_gesture_structures *//** \{ */
/******************************************************************************/

/** Gesture configuration structure */
typedef struct
{
    /* Common parameters */
    uint16_t resolutionX;                                       /**< Widget maximum position X-axis */
    uint16_t resolutionY;                                       /**< Widget maximum position Y-axis */

    /* Enabled gesture */
    uint32_t gestureEnableMask;                                 /**< Enabled gesture mask */

    /* Timeout */
    uint16_t flickTimeoutMax;                                   /**< Flick maximum timeout */
    uint16_t edgeTimeoutMax;                                    /**< Edge Swipe maximum timeout */
    uint16_t clickTimeoutMax;                                   /**< Click maximum timeout */
    uint16_t clickTimeoutMin;                                   /**< Click minimum timeout */
    uint16_t secondClickIntervalMax;                            /**< Second Click maximum interval */
    uint16_t secondClickIntervalMin;                            /**< Second Click minimum interval */
    uint16_t longPressTimeoutMin;                               /**< Long Press minimum timeout */

    /* Distance */
    uint16_t zoomDistanceMin;                                   /**< Zoom minimum distance */
    uint16_t flickDistanceMin;                                  /**< Flick minimum distance */
    uint16_t scrollDistanceMin;                                 /**< Scroll minimum distance */
    uint16_t rotateDistanceMin;                                 /**< Rotate minimum distance */
    uint16_t edgeDistanceMin;                                   /**< Edge Swipe minimum distance */
    uint8_t secondClickDistanceMax;                             /**< Second Click maximum distance */
    uint8_t clickDistanceMax;                                   /**< Click maximum distance */
    uint8_t longPressDistanceMax;                               /**< Long Press maximum distance */

    /* Debounce */
    uint8_t zoomDebounce;                                       /**< Zoom debounce */
    uint8_t scrollDebounce;                                     /**< Scroll debounce */
    uint8_t rotateDebounce;                                     /**< Rotate debounce */

    /* Edge Swipe Specific */
    uint8_t edgeAngleMax;                                       /**< Edge Swipe maximum angle */
    uint8_t edgeEdgeSize;                                       /**< Edge Swipe border size */
} cy_stc_capsense_gesture_config_t;

/** Gesture position structure */
typedef struct
{
    uint16_t x;                                                 /**< X axis position */
    uint16_t y;                                                 /**< Y axis position */
} cy_stc_capsense_gesture_position_t;

/** Gesture One Finger Single Click context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_ofsc_context_t;

/** Gesture One Finger Double Click context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_ofdc_context_t;

/** Gesture One Finger Triple Click context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_oftc_context_t;

/** Gesture One Finger Click and Drag context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_ofcd_context_t;

/** Gesture Two Finger Single Click context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time of the first touch */
    uint32_t touchStartTime2;                                   /**< Touchdown time of the second touch */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position of the first touch */
    cy_stc_capsense_gesture_position_t touchStartPosition2;     /**< Touchdown position of the second touch */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_tfsc_context_t;

/** Gesture Two Finger Double Click context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time of the first touch */
    uint32_t touchStartTime2;                                   /**< Touchdown time of the second touch */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position of the first touch */
    cy_stc_capsense_gesture_position_t touchStartPosition2;     /**< Touchdown position of the second touch */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_tfdc_context_t;

/** Gesture One Finger Long Press context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_oflp_context_t;

/** Gesture Two Finger Long Press context structure */
typedef struct
{
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position of the first touch */
    cy_stc_capsense_gesture_position_t touchStartPosition2;     /**< Touchdown position of the second touch */
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    uint32_t touchStartTime2;                                   /**< Touchdown time */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_tflp_context_t;

/** Gesture One Finger Scroll context structure */
typedef struct
{
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
    uint8_t debounce;                                           /**< Gesture debounce counter */
    uint8_t direction;                                          /**< Last reported direction */
} cy_stc_capsense_ofsl_context_t;

/** Gesture Two Finger Scroll context structure */
typedef struct
{
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position of the first touch */
    cy_stc_capsense_gesture_position_t touchStartPosition2;     /**< Touchdown position of the second touch */
    uint8_t state;                                              /**< Gesture state */
    uint8_t debounce;                                           /**< Gesture debounce counter */
    uint8_t direction;                                          /**< Last reported direction */
} cy_stc_capsense_tfsl_context_t;

/** Gesture One Finger Flick context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_offl_context_t;

/** Gesture Two Finger Flick context structure */
typedef struct
{
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position of the first touch */
    cy_stc_capsense_gesture_position_t touchStartPosition2;     /**< Touchdown position of the second touch */
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    uint32_t touchStartTime2;                                   /**< Touchdown time */
    uint8_t state;                                              /**< Gesture state */
} cy_stc_capsense_tffl_context_t;

/** Gesture One Finger Edge Swipe context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
    uint8_t edge;                                               /**< Detected edge */
} cy_stc_capsense_ofes_context_t;

/** Gesture Two Finger Edge Swipe context structure */
typedef struct
{
    uint32_t touchStartTime1;                                   /**< Touchdown time */
    uint32_t touchStartTime2;                                   /**< Touchdown time */
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position of the first touch */
    cy_stc_capsense_gesture_position_t touchStartPosition2;     /**< Touchdown position of the second touch */
    uint8_t state;                                              /**< Gesture state */
    uint8_t edge;                                               /**< Detected edge */
} cy_stc_capsense_tfes_context_t;

/** Gesture Two Finger Zoom context structure */
typedef struct
{
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position of the first touch */
    cy_stc_capsense_gesture_position_t touchStartPosition2;     /**< Touchdown position of the second touch */
    uint16_t distanceX;                                         /**< History of X-axis displacement */
    uint16_t distanceY;                                         /**< History of Y-axis displacement */
    uint8_t state;                                              /**< Gesture state */
    uint8_t debounce;                                           /**< Gesture debounce counter */
} cy_stc_capsense_tfzm_context_t;

/** Gesture One Finger Rotate context structure */
typedef struct
{
    cy_stc_capsense_gesture_position_t touchStartPosition1;     /**< Touchdown position */
    uint8_t state;                                              /**< Gesture state */
    uint8_t history;                                            /**< History of detected movements */
    uint8_t debounce;                                           /**< Gesture debounce counter */
} cy_stc_capsense_ofrt_context_t;

/** Gesture global context structure */
typedef struct
{
    cy_stc_capsense_gesture_position_t position1;               /**< Current position of the first touch */
    cy_stc_capsense_gesture_position_t positionLast1;           /**< Previous position of the first touch */
    cy_stc_capsense_gesture_position_t position2;               /**< Current position of the second touch */
    cy_stc_capsense_gesture_position_t positionLast2;           /**< Previous position of the second touch */

    uint32_t timestamp;                                         /**< Current timestamp */
    uint32_t detected;                                          /**< Detected gesture mask */
    uint32_t direction;                                         /**< Mask of direction of detected gesture */
    uint32_t idTrack;                                           /**< Finger tracking ID (1=direct, 3=cross) */

    cy_stc_capsense_ofsc_context_t ofscContext;                 /**< One-finger single click gesture context */
    cy_stc_capsense_ofdc_context_t ofdcContext;                 /**< One-finger double click gesture context */
    cy_stc_capsense_oftc_context_t oftcContext;                 /**< One-finger triple click gesture context */
    cy_stc_capsense_tfsc_context_t tfscContext;                 /**< Two-finger single click gesture context */
    cy_stc_capsense_tfdc_context_t tfdcContext;                 /**< Two-finger double click gesture context */
    cy_stc_capsense_oflp_context_t oflpContext;                 /**< One-finger long press gesture context */
    cy_stc_capsense_tflp_context_t tflpContext;                 /**< Two-finger long press gesture context */
    cy_stc_capsense_ofcd_context_t ofcdContext;                 /**< One-finger click and drag gesture context */
    cy_stc_capsense_ofsl_context_t ofslContext;                 /**< One-finger scroll gesture context */
    cy_stc_capsense_tfsl_context_t tfslContext;                 /**< Two-finger scroll gesture context */
    cy_stc_capsense_offl_context_t offlContext;                 /**< One-finger flick gesture context */
    cy_stc_capsense_tffl_context_t tfflContext;                 /**< Two-finger flick gesture context */
    cy_stc_capsense_ofes_context_t ofesContext;                 /**< One-finger edge swipe gesture context */
    cy_stc_capsense_tfes_context_t tfesContext;                 /**< Two-finger edge swipe gesture context */
    cy_stc_capsense_ofrt_context_t ofrtContext;                 /**< One-finger rotate gesture context */
    cy_stc_capsense_tfzm_context_t tfzmContext;                 /**< Two-finger zoom gesture context */

    uint8_t numPosition;                                        /**< Current number of touches */
    uint8_t numPositionLast;                                    /**< Previous number of touches */
} cy_stc_capsense_gesture_context_t;

/** \} */


/*******************************************************************************
* Function Prototypes
*******************************************************************************/

/******************************************************************************/
/** \cond SECTION_CAPSENSE_INTERNAL */
/** \addtogroup group_capsense_internal *//** \{ */
/******************************************************************************/

/*******************************************************************************
* Function Name: Cy_CapSense_Gesture_ResetState
****************************************************************************//**
*
* Initializes internal variables and states.
*
* \param context
* The pointer to the gesture context structure
* \ref cy_stc_capsense_gesture_context_t.
*
*******************************************************************************/
void Cy_CapSense_Gesture_ResetState(
                cy_stc_capsense_gesture_context_t * context);


void Cy_CapSense_Gesture_Filtering(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrSingleClick(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrDoubleClick(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrTripleClick(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrClickDrag(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrScroll(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrFlick(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrEdgeSwipe(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrRotate(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeOneFgrLongPress(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeTwoFgrSingleClick(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeTwoFgrDoubleClick(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeTwoFgrScroll(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeTwoFgrFlick(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeTwoFgrEdgeSwipe(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeTwoFgrZoom(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
void Cy_CapSense_Gesture_DecodeTwoFgrLongPress(
                const cy_stc_capsense_gesture_config_t * config,
                cy_stc_capsense_gesture_context_t * context);
/** \} \endcond */

/*******************************************************************************
* Macros
*******************************************************************************/

/******************************************************************************/
/** \addtogroup group_capsense_macros_gesture *//** \{ */
/******************************************************************************/
/* Enable and Detection */

/** No gesture detected */
#define CY_CAPSENSE_GESTURE_NO_GESTURE                      (0x00u)

/** Enable / detection mask of one-finger single click gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_SINGLE_CLICK_MASK      (0x000001u)
/** Enable / detection mask of one-finger double click gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_DOUBLE_CLICK_MASK      (0x000002u)
/** Enable / detection mask of one-finger click and drag gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_CLICK_DRAG_MASK        (0x000004u)
/** Enable / detection mask of two-finger single click gesture */
#define CY_CAPSENSE_GESTURE_TWO_FNGR_SINGLE_CLICK_MASK      (0x000008u)
/** Enable / detection mask of one-finger scroll gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_SCROLL_MASK            (0x000010u)
/** Enable / detection mask of two-finger scroll gesture */
#define CY_CAPSENSE_GESTURE_TWO_FNGR_SCROLL_MASK            (0x000020u)
/** Enable / detection mask of one-finger edge swipe gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_EDGE_SWIPE_MASK        (0x000040u)
/** Enable / detection mask of one-finger flick gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_FLICK_MASK             (0x000080u)
/** Enable / detection mask of one-finger rotate gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_ROTATE_MASK            (0x000100u)
/** Enable / detection mask of two-finger zoom gesture */
#define CY_CAPSENSE_GESTURE_TWO_FNGR_ZOOM_MASK              (0x000200u)
/** Enable / detection mask of one-finger long press gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_LONG_PRESS_MASK        (0x000400u)
/** Enable / detection mask of one-finger triple click gesture */
#define CY_CAPSENSE_GESTURE_ONE_FNGR_TRIPLE_CLICK_MASK      (0x000800u)
/** Detection mask of Touchdown */
#define CY_CAPSENSE_GESTURE_TOUCHDOWN_MASK                  (0x002000u)
/** Detection mask of Lift Off */
#define CY_CAPSENSE_GESTURE_LIFTOFF_MASK                    (0x004000u)
/** Gesture enable filtering mask */
#define CY_CAPSENSE_GESTURE_FILTERING_MASK                  (0x008000u)
/** Enable / detection mask of two-finger double click gesture */
#define CY_CAPSENSE_GESTURE_TWO_FNGR_DOUBLE_CLICK_MASK      (0x010000u)
/** Enable / detection mask of two-finger long press gesture */
#define CY_CAPSENSE_GESTURE_TWO_FNGR_LONG_PRESS_MASK        (0x020000u)
/** Enable / detection mask of two-finger flick gesture */
#define CY_CAPSENSE_GESTURE_TWO_FNGR_FLICK_MASK             (0x040000u)
/** Enable / detection mask of two-finger edge swipe gesture */
#define CY_CAPSENSE_GESTURE_TWO_FNGR_EDGE_SWIPE_MASK        (0x080000u)

/** All gestures enable / detection mask */
#define CY_CAPSENSE_GESTURE_ALL_GESTURES_MASK               (0x0F0FFFu)


/* Direction Offsets */
/** Offset of direction of one-finger scroll gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_ONE_SCROLL     (0x00u)
/** Offset of direction of two-finger scroll gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_TWO_SCROLL     (0x02u)
/** Offset of direction of one-finger edge swipe gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_ONE_EDGE       (0x04u)
/** Offset of direction of one-finger rotate gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_ONE_ROTATE     (0x06u)
/** Offset of direction of two-finger zoom gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_TWO_ZOOM       (0x07u)
/** Offset of direction of one-finger flick gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_ONE_FLICK      (0x08u)
/** Offset of direction of two-finger edge swipe gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_TWO_EDGE       (0x0Bu)
/** Offset of direction of two-finger flick swipe gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OFFSET_TWO_FLICK      (0x0Du)

/* Direction Masks */
/** Mask of direction of one-finger scroll gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_ONE_SCROLL       (0x0003u)
/** Mask of direction of two-finger scroll gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_TWO_SCROLL       (0x000Cu)
/** Mask of direction of one-finger edge swipe gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_ONE_EDGE         (0x0030u)
/** Mask of direction of one-finger rotate gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_ONE_ROTATE       (0x0040u)
/** Mask of direction of two-finger zoom gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_TWO_ZOOM         (0x0080u)
/** Mask of direction of one-finger flick gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_ONE_FLICK        (0x0700u)
/** Mask of direction of two-finger edge swipe gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_TWO_EDGE         (0x1800u)
/** Mask of direction of two-finger flick gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_MASK_TWO_FLICK        (0xE000u)

/* Direction */
/** CLOCKWISE direction of Rotate gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_CW                    (0x00u)
/** COUNTER CLOCKWISE direction of Rotate gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_CCW                   (0x01u)

/** ZOOM-IN direction of Zoom gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_IN                    (0x00u)
/** ZOOM-OUT direction of Zoom gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_OUT                   (0x01u)

/** UP direction of Scroll, Flick and Edge Swipe gestures */
#define CY_CAPSENSE_GESTURE_DIRECTION_UP                    (0x00u)
/** DOWN direction of Scroll, Flick and Edge Swipe gestures */
#define CY_CAPSENSE_GESTURE_DIRECTION_DOWN                  (0x01u)
/** RIGHT direction of Scroll, Flick and Edge Swipe gestures */
#define CY_CAPSENSE_GESTURE_DIRECTION_RIGHT                 (0x02u)
/** LEFT direction of Scroll, Flick and Edge Swipe gestures */
#define CY_CAPSENSE_GESTURE_DIRECTION_LEFT                  (0x03u)
/** UP-RIGHT direction of Flick gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_UP_RIGHT              (0x04u)
/** DOWN-LEFT direction of Flick gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_DOWN_LEFT             (0x05u)
/** DOWN-RIGHT direction of Flick gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_DOWN_RIGHT            (0x06u)
/** UP-LEFT direction of Flick gesture */
#define CY_CAPSENSE_GESTURE_DIRECTION_UP_LEFT               (0x07u)

/** \} */

#if defined(__cplusplus)
}
#endif

#endif /* CY_CAPSENSE_GESTURE_LIB_H */


/* [] END OF FILE */
