"""Offline checks for the two paid Tripo task boundaries."""

import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parents[1] / "rylogic-asset-generator"))
import tripo


class TripoTests(unittest.TestCase):
	"""Check request contents and interruption recovery without network access."""

	def test_draft_and_texture(self):
		"""The second task must upload the approved file, not reuse a geometry task ID."""
		# Simulate a lost polling connection after each paid request.
		for stage in ("geometry", "texture"):
			with self.subTest(stage=stage), tempfile.TemporaryDirectory() as directory:
				folder = Path(directory)
				(folder / "job.json").write_text(json.dumps(dict(stage=stage, reference="reference.png", faces=20000,
					model="v3.5-20261108", quality="detailed", delight=True)))
				(folder / "reference.png").write_bytes(b"concept")
				(folder / "approved.glb").write_bytes(b"edited model")
				replies = [{"file_token": "image"}]
				if stage == "texture":
					replies.append({"file_token": "approved"})
				replies.extend([{"task_id": "paid"}, TimeoutError()])
				with patch.object(tripo, "Request", side_effect=replies) as request, self.assertRaises(TimeoutError):
					tripo.Run(folder, "submit")
				endpoint, body = request.call_args_list[-2].args
				params = json.loads(body)
				if stage == "geometry":
					self.assertEqual(endpoint, "generation/image-to-model")
					self.assertEqual(params["input"], "image")
					self.assertFalse(params["texture"] or params["pbr"])
				else:
					self.assertIn(b"edited model", request.call_args_list[1].args[1])
					self.assertEqual(endpoint, "models/texture")
					self.assertEqual(params["input"], "approved")
					self.assertEqual(params["texture_prompt"], {"image": "image"})
					self.assertTrue(params["pbr"])

				# The signed download is separate from authenticated task polling.
				success = {"status": "success", "output": {"model_url": "https://example.invalid/test.glb"}}
				with patch.object(tripo, "Request", return_value=success) as request, patch.object(tripo.urllib.request, "urlopen", return_value=io.BytesIO(b"model")):
					tripo.Run(folder, "resume")
					request.assert_called_once_with("tasks/paid")
				self.assertEqual((folder / "model.glb").read_bytes(), b"model")

	def test_resume_without_receipt(self):
		"""A missing receipt must not turn resume into a purchase."""
		# A manifest alone is not evidence of an accepted task.
		with tempfile.TemporaryDirectory() as directory, patch.object(tripo, "Request") as request:
			folder = Path(directory)
			(folder / "job.json").write_text("{}")
			with self.assertRaises(FileNotFoundError):
				tripo.Run(folder, "resume")
			request.assert_not_called()


if __name__ == "__main__":
	# Run only this worker's offline cases.
	unittest.main()
