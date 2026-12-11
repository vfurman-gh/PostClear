"""Regression tests for PostClear F05, F06, and F13 collision-model fixes (cammagic/oracle-fixes-025)."""

from __future__ import annotations

import unittest
import numpy as np

from context_parser import parse_context_dump
from geometry.heightfield_engine import (
    MillHeightfieldVerifier,
    UnsupportedMotionError,
)
from geometry.models import (
    BoxStock3D,
    CollisionKind,
    MillToolGeometry,
    MotionKind,
    MotionSegment,
    SolidMeshStock3D,
    ToolAssembly,
    Vector3D,
    WorkpieceDefinition,
)


def _box_mesh(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    verts = np.array(
        [
            [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
            [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
        ],
        dtype=np.float32,
    )
    faces = np.array(
        [
            [0, 2, 1], [0, 3, 2],
            [4, 5, 6], [4, 6, 7],
            [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6],
            [0, 4, 7], [0, 7, 3],
            [1, 2, 6], [1, 6, 5],
        ],
        dtype=np.int32,
    )
    return SolidMeshStock3D.from_mesh(verts, faces)


class TestOracleFixes025(unittest.TestCase):
    def test_f05_shank_rub_contact_at_struck_cell_and_on_rapid(self) -> None:
        """F05: SHANK_RUB records struck stock cell (not move endpoint) and fires on RAPID moves too."""
        stock = BoxStock3D(x_min=-25.0, x_max=25.0, y_min=-20.0, y_max=20.0, z_min=-25.0, z_max=0.0)
        tool = ToolAssembly(
            tool_id=1,
            name="SHORT_FLUTE",
            geometry=MillToolGeometry(
                diameter=10.0,
                corner_radius=0.0,
                flute_length=12.0,
                body_length=40.0,
                overall_length=60.0,
                shaft_diameter=10.0,
                holder_sections=[(30.0, 40.0)],
            ),
        )
        # Case 1: Deep linear feed where endpoint Z + flute_len = -26 < stock z_min (-25)
        v1 = MillHeightfieldVerifier(cell_size_mm=0.5, holder_margin_mm=0.0, min_collision_volume_mm3=0.01)
        v1.reset(WorkpieceDefinition(stock=stock))
        v1.load_tool(tool)
        seg_feed = MotionSegment(
            segment_id=0, op_id="OP1", sec_id=0, motion=MotionKind.LINEAR,
            start=Vector3D(-20.0, 0.0, -38.0), end=Vector3D(20.0, 0.0, -38.0),
            feedrate_mmpm=1000.0, spindle_rpm=6000.0, duration_sec=2.4,
        )
        ev1 = v1.step(seg_feed)
        shank_cols = [c for c in ev1.collisions if c.kind == CollisionKind.SHANK_RUB]
        self.assertTrue(len(shank_cols) >= 1)
        # Contact point must lie on the struck stock surface (Z == 0.0), not at endpoint Z = -26.0
        self.assertGreaterEqual(shank_cols[0].contact_point.z, -1.0)
        self.assertLessEqual(abs(shank_cols[0].contact_point.x), 25.0)

        # Case 2: Rapid move with shank plowing through uncut stock must also emit SHANK_RUB
        v2 = MillHeightfieldVerifier(cell_size_mm=0.5, holder_margin_mm=0.0, min_collision_volume_mm3=0.01)
        v2.reset(WorkpieceDefinition(stock=stock))
        v2.load_tool(tool)
        seg_rapid = MotionSegment(
            segment_id=1, op_id="OP2", sec_id=0, motion=MotionKind.RAPID,
            start=Vector3D(-20.0, 0.0, -20.0), end=Vector3D(20.0, 0.0, -20.0),
            feedrate_mmpm=10000.0, spindle_rpm=6000.0, duration_sec=0.24,
        )
        ev2 = v2.step(seg_rapid)
        self.assertTrue(any(c.kind == CollisionKind.SHANK_RUB for c in ev2.collisions))

    def test_f06_cycle_preserves_movement_and_repos_moves_and_strict_3axis_raises(self) -> None:
        """F06: onCyclePoint keeps movement metadata on expandedMoves/reposMoves; strict_3axis rejects tilted/5D."""
        dump = {
            "unit": 1,
            "sections": [
                {
                    "id": 0,
                    "type": 0,
                    "params": {"operation-comment": "DRILL_1"},
                    "events": [
                        {"type": "onCycle"},
                        {
                            "type": "onCyclePoint",
                            "x": 0.0, "y": 0.0, "z": -5.0,
                            "reposMoves": [
                                {"type": "onLinear", "sx": -20.0, "sy": 0.0, "sz": 5.0, "x": 0.0, "y": 0.0, "z": 5.0, "feed": 10000.0, "movement": 15}
                            ],
                            "afterReposMoves": [
                                {"type": "onLinear", "sx": 0.0, "sy": 0.0, "sz": 5.0, "x": 0.0, "y": 0.0, "z": -5.0, "feed": 500.0, "movement": 10}
                            ],
                            "expandedMoves": [],
                        },
                        {"type": "onCycleEnd"},
                    ],
                }
            ],
        }
        segs = parse_context_dump(dump)
        self.assertEqual(len(segs), 2)
        self.assertEqual(segs[0].metadata.get("movement"), 15)
        self.assertTrue(segs[0].metadata.get("from_repos"))
        self.assertEqual(segs[1].metadata.get("movement"), 10)

        # strict_3axis=True raises UnsupportedMotionError on tilted_section or multi_axis
        v = MillHeightfieldVerifier(cell_size_mm=0.5, strict_3axis=True)
        v.reset(WorkpieceDefinition(stock=BoxStock3D(-10, 10, -10, 10, -10, 0)))
        tilted_seg = MotionSegment(
            segment_id=0, op_id="OP_3PLUS2", sec_id=0, motion=MotionKind.LINEAR,
            start=Vector3D(0.0, 0.0, 5.0), end=Vector3D(5.0, 0.0, 5.0),
            feedrate_mmpm=1000.0, spindle_rpm=6000.0, duration_sec=0.3,
            metadata={"tilted_section": True},
        )
        with self.assertRaises(UnsupportedMotionError):
            v.step(tilted_seg)

    def test_f13_zero_z_pad_for_exact_mesh_oracle(self) -> None:
        """F13: mesh_tol_pad_z_mm=0.0 avoids false RAPID_INTO_STOCK on a 0.02 mm clear rapid."""
        solid = _box_mesh(-25.0, 25.0, -20.0, 20.0, -25.0, 0.0)
        tool = ToolAssembly(
            tool_id=1, name="EM8",
            geometry=MillToolGeometry(diameter=8.0, corner_radius=0.0, flute_length=20.0, body_length=30.0, overall_length=60.0),
        )
        v_zero = MillHeightfieldVerifier(cell_size_mm=0.5, mesh_tol_pad_z_mm=0.0, min_collision_volume_mm3=0.01)
        v_zero.reset(WorkpieceDefinition(stock=solid, is_stl_derived=True))
        v_zero.load_tool(tool)
        seg = MotionSegment(
            segment_id=0, op_id="SKIM", sec_id=0, motion=MotionKind.RAPID,
            start=Vector3D(-10.0, 0.0, 0.02), end=Vector3D(10.0, 0.0, 0.02),
            feedrate_mmpm=10000.0, spindle_rpm=6000.0, duration_sec=0.12,
        )
        ev = v_zero.step(seg)
        self.assertFalse(any(c.kind == CollisionKind.RAPID_INTO_STOCK for c in ev.collisions))

    def test_f12_circular_preserves_full_circle_and_sweep_metadata(self) -> None:
        """Task 029: context_parser copies fullCircle and sweep (rad) into segment metadata."""
        import math

        dump = {
            "unit": 1,
            "sections": [
                {
                    "id": 0,
                    "type": 0,
                    "params": {"operation-comment": "CIRC_OP"},
                    "events": [
                        {
                            "type": "onCircular",
                            "cw": True,
                            "sx": 20.0, "sy": 0.0, "sz": -5.0,
                            "x": 20.0, "y": -0.0005, "z": -5.0,
                            "cx": 0.0, "cy": 0.0, "cz": -5.0,
                            "radius": 20.0,
                            "sweep": 2.0 * math.pi,
                            "fullCircle": True,
                            "plane": 0,
                            "feed": 1000.0,
                            "movement": 2,
                        },
                        {
                            "type": "onCyclePoint",
                            "x": 0.0, "y": 0.0, "z": -10.0,
                            "expandedMoves": [
                                {
                                    "type": "onCircular",
                                    "cw": False,
                                    "sx": 5.0, "sy": 0.0, "sz": -5.0,
                                    "x": 5.0, "y": 0.0, "z": -10.0,
                                    "cx": 0.0, "cy": 0.0, "cz": -5.0,
                                    "radius": 5.0,
                                    "sweep": 2.0 * math.pi,
                                    "fullCircle": True,
                                    "plane": 0,
                                    "feed": 500.0,
                                    "movement": 2,
                                }
                            ],
                        },
                    ],
                }
            ],
        }
        segs = parse_context_dump(dump)
        self.assertEqual(len(segs), 2)
        for seg in segs:
            self.assertTrue(seg.is_arc)
            self.assertIs(seg.metadata.get("full_circle"), True)
            self.assertAlmostEqual(seg.metadata.get("sweep_rad"), 2.0 * math.pi, places=6)


if __name__ == "__main__":
    unittest.main()
