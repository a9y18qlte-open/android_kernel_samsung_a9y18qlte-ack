/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_CAMSS_ISP_H
#define _UAPI_LINUX_QCOM_CAMSS_ISP_H

#include <linux/v4l2-controls.h>

/*
 * Controls of the VFE PIX line for Bayer input. The colour saturation is
 * V4L2_CID_SATURATION, where 128 leaves the colours unchanged.
 */

/* Integer, in 10-bit sensor units, sensor white stays at full scale */
#define V4L2_CID_QCOM_CAMSS_BLACK_LEVEL		(V4L2_CID_USER_QCOM_CAMSS_BASE + 0)

/* __u16[3], red, green and blue gain, 128 is a gain of 1.0 */
#define V4L2_CID_QCOM_CAMSS_WB_GAINS		(V4L2_CID_USER_QCOM_CAMSS_BASE + 1)

/* __s32[3][3], one row per output colour in RGB order, 128 is 1.0 */
#define V4L2_CID_QCOM_CAMSS_COLOR_MATRIX	(V4L2_CID_USER_QCOM_CAMSS_BASE + 2)

/* __u16[513], 14-bit output level at evenly spaced linear input levels */
#define V4L2_CID_QCOM_CAMSS_GAMMA		(V4L2_CID_USER_QCOM_CAMSS_BASE + 3)

/*
 * __u16[4][221], gains for R, Gr, Gb and B on a grid of 17 columns and 13 rows
 * that spans the sensor image, 1024 is a gain of 1.0
 */
#define V4L2_CID_QCOM_CAMSS_LENS_SHADING	(V4L2_CID_USER_QCOM_CAMSS_BASE + 4)

#define QCOM_CAMSS_GAMMA_POINTS			513
#define QCOM_CAMSS_LSC_COLUMNS			17
#define QCOM_CAMSS_LSC_ROWS			13
#define QCOM_CAMSS_LSC_NODES \
	(QCOM_CAMSS_LSC_COLUMNS * QCOM_CAMSS_LSC_ROWS)

#endif
