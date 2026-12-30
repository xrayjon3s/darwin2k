#include "d2k_fixture.h"

#include <payload.h>

namespace {

class PayloadTest : public D2kTest {
 protected:
  void SetUp() override {
    pl.verboseLevel = SO_ERRORS;
    ASSERT_TRUE(pl.initFromFile("p/ss/ssPayload"));
    // the test isn't conclusive without an offset
    ASSERT_GT(abs(pl.l->com), 0.01);
  }

  // The world-space pose of the connector.
  void ExpectConnectorAt(const triple &x, const quaternion &q) {
    const tmatrix &frame = pl.getConnector(0)->frame;
    ExpectNear(pl.l->T(triple(frame(0, 3), frame(1, 3), frame(2, 3))), x,
               1e-12);
    for (const triple &dir : {triple(1, 0, 0), triple(0, 1, 0)}) {
      ExpectNear(pl.l->Q * frame.transformDirection(dir) * (~pl.l->Q),
                 q * dir * (~q), 1e-12);
    }
  }

  payload pl;
};

TEST_F(PayloadTest, ConnectorStaysAtTool) {
  triple x(1, 2, 3);
  quaternion q(cos(0.4), sin(0.4) * triple(0, 0, 1));
  ASSERT_TRUE(pl.alignConnectorToPose(x, q, 0));
  ExpectConnectorAt(x, q);

  // also if the tool turns a lot at once
  x = triple(-1, 0.5, 2);
  q = quaternion(cos(1.2), sin(1.2) * triple(1, 0, 0));
  pl.updatePose(x, q);
  ExpectConnectorAt(x, q);
}

}  // namespace
