#include <assert.h>
#include <math.h>
#include "alg_imu_ekf.h"
#include "alg_imu_eskf.h"
#include "alg_motion.h"
#include "alg_power.h"
#include "app_config.h"
#include "app_protocol.h"
#include "app_referee.h"
#include "dev_dji_dt7.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"

const AppCommunicationConfig g_app_communication_config = {0};

int main(void)
{
  HostResetEnv();

  ImuEkfObject ekf;
  assert(ImuEkfInit(&ekf, 0.001f, 9.81f) == 0);
  float g[3] = {0.0f, 0.0f, 0.0f};
  float a[3] = {0.0f, 0.0f, 9.81f};
  for (int i = 0; i < 100; ++i)
  {
    assert(ImuEkfStep(&ekf, g, a) == kAlgMatrixOk);
  }

  ImuEskfObject eskf;
  assert(ImuEskfInit(&eskf, 0.001f, 9.81f) == 0);
  for (int i = 0; i < 100; ++i)
  {
    assert(ImuEskfStep(&eskf, g, a) == kAlgMatrixOk);
  }

  PowerBudgetConfig pc;
  PowerBudgetConfigInit(&pc);
  PowerBudgetController pb;
  assert(PowerBudgetInit(&pb, &pc));
  assert(isfinite(PowerBudgetUpdate(&pb, 80.0f, 60.0f, false, 0.0f, false, 0U)));

  VisionProtocolInit();
  Dt7Init();
  RefereeInit(&g_referee, NULL, NULL);

  return 0;
}
