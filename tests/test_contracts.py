import unittest

from pipeline.parameters import OutputPolicy


class ContractTests(unittest.TestCase):
    def test_output_policy_modes(self):
        for options in ({}, {'no_output': True}, {'dry_run': True}):
            OutputPolicy(**options)
        with self.assertRaises(ValueError):
            OutputPolicy(no_output=True, dry_run=True)
