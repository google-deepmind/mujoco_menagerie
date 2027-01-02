# Copyright 2022 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Regression tests for Shadow Hand finger flexion."""

import pathlib

import mujoco
from absl.testing import absltest
from absl.testing import parameterized

_HAND_DIR = pathlib.Path(__file__).parent.parent / 'shadow_hand'


class ShadowHandTest(parameterized.TestCase):
  @parameterized.product(
    side=('right', 'left'), finger=('FF', 'MF', 'RF', 'LF')
  )
  def test_j3_reaches_full_flexion(self, side, finger):
    model = mujoco.MjModel.from_xml_path(str(_HAND_DIR / f'{side}_hand.xml'))
    model.opt.gravity[:] = 0
    data = mujoco.MjData(model)
    prefix = side[0] + 'h_'
    joint = f'{finger}J3'
    target = model.joint(prefix + joint).range[1]
    data.actuator(f'{prefix}A_{joint}').ctrl[0] = target

    mujoco.mj_step(model, data, nstep=round(1.5 / model.opt.timestep))

    self.assertAlmostEqual(
      data.joint(prefix + joint).qpos[0], target, delta=1e-3
    )
    self.assertEmpty(data.contact)


if __name__ == '__main__':
  absltest.main()
