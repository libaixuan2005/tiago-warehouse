"""Ensure ambiguous instructions and mismatched model proposals cannot start a delivery."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from semantic_orders import parse_instruction  # noqa: E402


class SemanticOrdersTest(unittest.TestCase):
    text = "把一号货架的纸箱送到Ｃ区，二号架送A区，五号架送B区。"

    def test_model_is_called_for_each_order(self):
        generate = Mock(side_effect=[
            json.dumps({"source": source, "destination": destination})
            for source, destination in [("shelf1", "C"), ("shelf2", "A"), ("shelf5", "B")]
        ])
        orders, outputs = parse_instruction(self.text, generate)
        self.assertEqual(orders, "shelf1:C,shelf2:A,shelf5:B")
        self.assertEqual(len(outputs), generate.call_count)
        self.assertEqual(generate.call_count, 3)

    def test_mismatch_rejects_entire_batch(self):
        generate = Mock(return_value='{"source":"shelf1","destination":"A"}')
        with self.assertRaisesRegex(ValueError, "不一致"):
            parse_instruction(self.text, generate)

    def test_invalid_instruction_never_calls_model(self):
        for text in (
            self.text.replace("五号架", "一号架"),
            self.text.replace("B区", "C区"),
            self.text.replace("五号架", "十号架"),
            self.text.replace("纸箱", "水瓶"),
            "不要" + self.text,
        ):
            with self.subTest(text=text):
                generate = Mock()
                with self.assertRaises(ValueError):
                    parse_instruction(text, generate)
                generate.assert_not_called()
