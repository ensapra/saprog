"""Curriculum stage shown in training progress."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.training import (  # noqa: E402
    CURRICULUM_STAGES,
    CURRICULUM_WINDOW,
    CommandSampler,
    curriculum_stage_label,
    curriculum_summary,
    curriculum_text,
)


class CurriculumDisplayTests(unittest.TestCase):
    def worker(self, stage, outcomes):
        sampler = CommandSampler(curriculum=True)
        sampler.stage = stage
        for row in outcomes:
            sampler.outcomes.append(row)
        return sampler.state()

    def test_stage_requirements_and_current_window(self):
        states = [self.worker(1, [(True, .4, .2), (False, .6, .3)]),
                  self.worker(1, [(True, .5, .1)])]
        summary = curriculum_summary(states)
        self.assertEqual(summary["name"], "forward")
        self.assertEqual(summary["next"], "translation")
        self.assertEqual(summary["window"], 3)
        self.assertEqual(summary["window_needed"], 2*CURRICULUM_WINDOW)
        self.assertAlmostEqual(summary["requirements"]["survival"]["current"], 2/3)
        self.assertAlmostEqual(summary["requirements"]["progress"]["current"], .5)
        record = {"curriculum_summary": summary}
        self.assertEqual(curriculum_stage_label(record), f"stage 2/{len(CURRICULUM_STAGES)} forward")
        text = curriculum_text(record)
        self.assertIn("forward commands only", text)
        self.assertIn("survival 67% / 85%", text)
        self.assertIn("progress 50% / 50% ✓", text)
        self.assertIn("3/80 episodes", text)

    def test_walking_stages_need_85_percent_survival_and_standing_95(self):
        walking = CommandSampler(curriculum=True)
        walking.stage = 1
        for index in range(CURRICULUM_WINDOW):
            walking.record_outcome(index % 10 != 0, .6, .3)  # 90% survival
        self.assertEqual(walking.stage, 2)
        standing = CommandSampler(curriculum=True)
        for index in range(CURRICULUM_WINDOW):
            standing.record_outcome(index % 10 != 0, 1., 0.)  # 90% survival
        self.assertEqual(standing.stage, 0)

    def test_least_advanced_worker_sets_the_stage(self):
        summary = curriculum_summary([self.worker(2, []), self.worker(1, [])])
        self.assertEqual(summary["name"], "forward")
        self.assertIn("Workers: translation, forward", curriculum_text({"curriculum_summary": summary}))

    def test_stand_and_final_stages(self):
        stand = curriculum_summary([self.worker(0, [(True, 1., 0.)])])
        self.assertEqual(set(stand["requirements"]), {"survival", "standing"})
        final = curriculum_summary([self.worker(len(CURRICULUM_STAGES)-1, [])])
        self.assertIsNone(final["next"])
        self.assertIn("Final stage", curriculum_text({"curriculum_summary": final}))

    def test_older_records_still_display(self):
        self.assertEqual(curriculum_text({"curriculum": ["stand", "stand"]}), "Curriculum: stand, stand")
        self.assertEqual(curriculum_text({}), "Curriculum: initializing")
        self.assertEqual(curriculum_stage_label({}), "")


if __name__ == "__main__":
    unittest.main()
