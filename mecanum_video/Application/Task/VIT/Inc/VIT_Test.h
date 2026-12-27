//
//

#ifndef VIT_TEST_H
#define VIT_TEST_H

#include "video_vit.h"

/* Set test_config in VIT_Test.c, then call from StartDisplayTask. */
WifiSpiStatus VIT_Test_Init(void);

/* Pace the test and send one generated 188 x 120 image to Seekfree Assistant. */
VideoVitStatus VIT_Test(void);

#endif //VIT_TEST_H
