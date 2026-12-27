"""Offline checks for the Studio catalogue and confirmed Studio jobs."""

import base64
import hashlib
import io
from email.message import Message
from itertools import product
import json
from pathlib import Path
import sys
import tempfile
import unittest
import urllib.parse
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parents[1] / "rylogic-asset-generator"))
import tripo
import studio


class StudioTests(unittest.TestCase):
	"""Verify the Studio probe stays read-only across both MCP response types."""

	def test_renewable_consent(self):
		"""Bind the renewable authorization request and token exchange to the same callback and verifier."""
		# Replace both browser and HTTP traffic, including the local callback listener.
		with patch.object(studio, "HTTPServer") as server, patch.object(studio.webbrowser, "open") as browser, patch.object(studio.urllib.request, "urlopen") as send:
			listener = server.return_value.__enter__.return_value
			listener.server_port = 43210
			listener.handle_request.side_effect = lambda: setattr(listener, "result", {"code": ["offline"]})
			send.side_effect = [io.BytesIO(b'{"client_id":"test"}'), io.BytesIO(b'{"access_token":"placeholder","refresh_token":"renew","expires_in":3600}')]
			with patch.object(studio.credentials, "Save") as save:
				self.assertEqual(studio.SignIn()[0], "test")
				save.assert_called_once_with("test", "renew")

			# Request only the job permissions and renewable access, never billing or account management.
			registration = json.loads(send.call_args_list[0].args[0].data)
			self.assertEqual(registration["token_endpoint_auth_method"], "none")
			self.assertEqual(registration["scope"], "asset:read task:read asset:upload asset:create asset:edit asset:download offline_access")
			self.assertEqual(registration["grant_types"], ["authorization_code", "refresh_token"])
			auth = urllib.parse.parse_qs(urllib.parse.urlsplit(browser.call_args.args[0]).query)
			self.assertEqual(auth["scope"], [registration["scope"]])
			self.assertEqual(auth["state"], [listener.state])
			self.assertEqual(auth["redirect_uri"], registration["redirect_uris"])
			for call in send.call_args_list:
				# Both OAuth endpoints must see the actual product rather than urllib's default identity.
				self.assertTrue(call.args[0].get_header("User-agent").startswith("Rylogic-Asset-Generator/"))
			token = urllib.parse.parse_qs(send.call_args.args[0].data.decode())
			self.assertEqual(token["redirect_uri"], auth["redirect_uri"])
			self.assertEqual(token["resource"], [studio.RESOURCE])
			digest = hashlib.sha256(token["code_verifier"][0].encode()).digest()
			self.assertEqual(auth["code_challenge"], [base64.urlsafe_b64encode(digest).decode().rstrip("=")])

	def test_grant_permissions(self):
		"""Reject unrelated permissions, incomplete grants and missing offline authorization."""
		# Neither a partial nor an over-privileged grant may become the user's saved connection.
		with patch.object(studio.credentials, "Save") as save, patch.object(studio, "Open") as send:
			for scopes in ("asset:read", studio.SCOPES + " billing:read", studio.ASSET_SCOPES):
				send.return_value = io.BytesIO(json.dumps(dict(scope=scopes, access_token="placeholder")).encode())
				with self.assertRaises(RuntimeError):
					studio.Exchange("test", grant_type="authorization_code")
			save.assert_not_called()

	def test_renew_and_disconnect(self):
		"""Share a rotating grant between workers and revoke only the disposable test connection."""
		# Use real Windows DPAPI under a test-only target. All network and browser calls are mocked.
		with tempfile.TemporaryDirectory() as directory, patch.object(studio.credentials, "Target", return_value=Path(directory) / "test.dpapi"), patch.object(studio.webbrowser, "open") as browser, patch.object(studio, "Open") as send:
			try:
				self.assertFalse(studio.credentials.Connected())
				with self.assertRaisesRegex(RuntimeError, "Connect"):
					studio.Authorize()
				with studio.credentials.Locked():
					studio.credentials.Save("test", "first")
				self.assertNotIn(b"refresh_token", studio.credentials.Target().read_bytes())
				self.assertTrue(studio.credentials.Connected())
				send.side_effect = [io.BytesIO(json.dumps(dict(access_token=token, refresh_token=refresh, expires_in=3600)).encode())
					for token, refresh in (("one", "second"), ("two", "third"), ("three", "fourth"))]
				with patch.object(studio.time, "monotonic", return_value=10) as clock:
					# A running job shares the latest rotation with a second worker.
					access = studio.Authorize()
					self.assertEqual(access(), "one")
					self.assertEqual(studio.Authorize()(), "two")
					clock.return_value = 3610
					self.assertEqual(access(), "three")
				self.assertEqual([urllib.parse.parse_qs(call.args[0].data.decode())["refresh_token"][0] for call in send.call_args_list], ["first", "second", "third"])
				browser.assert_not_called()

				# A successful revocation must target the newest grant, not an access token or an obsolete rotation.
				send.side_effect = None
				response = send.return_value.__enter__.return_value
				response.status = 200
				response.geturl.return_value = studio.OAUTH + "revoke"
				studio.Disconnect(True)
				request = send.call_args.args[0]
				self.assertEqual(request.full_url, studio.OAUTH + "revoke")
				self.assertEqual(urllib.parse.parse_qs(request.data.decode()), dict(client_id=["test"], token=["fourth"], token_type_hint=["refresh_token"]))
				self.assertFalse(studio.credentials.Connected())
			finally:
				studio.credentials.Clear()

	def test_unreadable_grant(self):
		"""A damaged grant can be removed without pretending remote revocation succeeded."""
		# Do not silently create a replacement grant or submit a request with corrupt data.
		with tempfile.TemporaryDirectory() as directory, patch.object(studio.credentials, "Target", return_value=Path(directory) / "test.dpapi"), patch.object(studio, "Open") as send:
			studio.credentials.Target().write_bytes(b"broken")
			with self.assertRaisesRegex(RuntimeError, "Revocation not confirmed"):
				studio.Disconnect(True)
			self.assertFalse(studio.credentials.Connected())
			send.assert_not_called()

	def test_revocation_failure(self):
		"""Forget the local connection even if the provider is unreachable or online access is disabled."""
		# Never send a request against the user's existing connection.
		with patch.object(studio, "credentials") as store, patch.object(studio, "Open", side_effect=TimeoutError("offline")) as send:
			store.Read.return_value = ("client", "placeholder")
			for online in (False, True):
				with self.assertRaisesRegex(RuntimeError, "Revocation not confirmed"):
					studio.Disconnect(online)
			self.assertEqual(store.Clear.call_count, 2)
			send.assert_called_once()

	def test_refresh_failure(self):
		"""Only a definitive OAuth rejection clears the grant; a transient outage is recoverable."""
		# Neither failure can open the browser or trigger a second request.
		with patch.object(studio, "credentials") as store, patch.object(studio.webbrowser, "open") as browser, patch.object(studio.urllib.request, "urlopen") as send:
			store.Read.return_value = ("client", "placeholder")
			for code in (503, 400):
				send.side_effect = studio.urllib.error.HTTPError(studio.OAUTH + "token", code, "private", {}, io.BytesIO(b'{"error":"invalid_grant"}'))
				with self.assertRaisesRegex(RuntimeError, "HTTP 503" if code == 503 else "Click Connect"):
					studio.Authorize()
				self.assertEqual(store.Clear.call_count, int(code == 400))
			browser.assert_not_called()

	def test_registration_refusal(self):
		"""Show where a refusal occurred without opening a browser or logging provider data."""
		# Simulate a failure before any user authorization.
		error = studio.urllib.error.HTTPError(studio.OAUTH + "register", 403, "private detail", {}, io.BytesIO(b"private body"))
		with patch.object(studio, "HTTPServer"), patch.object(studio.webbrowser, "open") as browser, patch.object(studio.urllib.request, "urlopen", side_effect=error):
			with self.assertRaisesRegex(RuntimeError, "^Client registration: HTTP 403$"):
				studio.SignIn()
			browser.assert_not_called()

	def test_schema_is_not_round_trip_proof(self):
		"""An unrelated model key and matching field names cannot certify an edited mesh round-trip."""
		# A tool may accept uploaded files without converting them into texture-ready models.
		fields = {
			"tripo_create_image_upload_grant": ["size_bytes", "content_type"],
			"tripo_create_model_upload_grant": ["size_bytes", "format"],
			"tripo_import_model": ["resource_key", "skip_normalization"],
			"tripo_image_to_model": ["image_key"],
			"tripo_multiview_to_model": ["front", "back", "left", "right"],
			"tripo_texture_model": ["source_model_id", "images"],
			"tripo_export_model": ["format"],
			"other": ["model_key"],
		}
		tools = {name: {"properties": dict.fromkeys(keys, {})} for name, keys in fields.items()}
		with tempfile.TemporaryDirectory() as directory, patch("builtins.print") as output:
			studio.Report(Path(directory), tools)
			self.assertIn("unchanged geometry remain unverified", output.call_args_list[0].args[0])
			self.assertEqual(output.call_args.args[0], f"Saved {len(tools)} tool definitions.")
			self.assertEqual(json.loads((Path(directory) / "studio-asset-tools.json").read_text()), tools)
			self.assertFalse((Path(directory) / "studio-tools.json").exists())

	def test_protocol_selection(self):
		"""Accept the November revision but stop before listing tools on an unknown revision."""
		# Exercise the handshake without a network connection or a real grant.
		with patch.object(studio, "Open") as opened, patch.object(studio, "ReadResult") as read:
			opened.return_value.__enter__.return_value.geturl.return_value = studio.RESOURCE
			read.side_effect = [{"protocolVersion": "2025-11-25"}, {"tools": []}, {"protocolVersion": "2099-01-01"}]
			self.assertEqual(studio.Schemas(lambda: "offline"), {})
			self.assertEqual(opened.call_args.args[0].get_header("Mcp-protocol-version"), "2025-11-25")
			with self.assertRaisesRegex(RuntimeError, "2099-01-01"):
				studio.Schemas(lambda: "offline")
			self.assertEqual(opened.call_count, 4)

	def test_catalogue(self):
		"""Follow pagination and ignore stream notifications without running any advertised tool."""
		# A mix of JSON, empty notification acknowledgement and SSE mirrors Streamable HTTP.
		calls = []
		responses = iter([
			b'{"id":1,"result":{"protocolVersion":"2025-06-18"}}', b"",
			b'data: {"method":"notifications/message"}\n\ndata: {"id":2,"result":{"tools":[],"nextCursor":"next"}}\n\n',
			b'{"id":3,"result":{"tools":[{"name":"tripo_texture_model","inputSchema":{"properties":{"images":{}}}}]}}',
		])

		def Respond(request, timeout):
			"""Capture only requests to the Studio endpoint."""
			# A session ID issued on initialization must reach subsequent pages.
			self.assertEqual(request.full_url, studio.RESOURCE)
			self.assertTrue(request.get_header("User-agent").startswith("Rylogic-Asset-Generator/"))
			if calls:
				self.assertEqual(request.get_header("Mcp-session-id"), "session")
				self.assertEqual(request.get_header("Mcp-protocol-version"), "2025-06-18")
			calls.append(json.loads(request.data))
			response = io.BytesIO(next(responses))
			response.geturl = lambda: studio.RESOURCE
			response.headers = Message()
			response.headers["Content-Type"] = "text/event-stream" if len(calls) == 3 else "application/json"
			if len(calls) == 1:
				response.headers["Mcp-Session-Id"] = "session"
			return response

		with patch.object(studio.urllib.request, "urlopen", side_effect=Respond):
			tools = studio.Schemas(lambda: "offline")
		self.assertEqual([call["method"] for call in calls], ["initialize", "notifications/initialized", "tools/list", "tools/list"])
		self.assertEqual(calls[-1]["params"], {"cursor": "next"})
		with tempfile.TemporaryDirectory() as directory, patch("builtins.print") as output:
			studio.Report(Path(directory), tools)
			self.assertIn("unconfirmed", output.call_args_list[0].args[0])
			self.assertEqual(json.loads((Path(directory) / "studio-asset-tools.json").read_text()), tools)


class Download(io.BytesIO):
	"""A model download response with the length header the server declared."""

	def __init__(self, body, length):
		"""Serve 'body' while declaring 'length' bytes."""
		# Mirror the response attributes the worker reads.
		super().__init__(body)
		self.headers = {"Content-Length": str(length)}


class TripoTests(unittest.TestCase):
	"""Check request contents and interruption recovery without network access."""

	def test_draft_and_texture(self):
		"""Generate models directly or texture approved geometry, and export only the completed result."""
		# Capture actual PUT bytes and signed headers, never contact Studio.
		model = b"glTF\x02\x00\x00\x00\x10\x00\x00\x00test"
		def Storage(request, stage, timeout):
			"""Serve both storage operations without MCP authorization."""
			# A signed storage URL must work independently of the Studio token.
			self.assertFalse(request.has_header("Authorization"))
			if request.get_method() == "GET":
				self.assertEqual(request.full_url, "https://example.invalid/export")
				return Download(model, len(model))
			self.assertEqual(request.get_method(), "PUT")
			self.assertEqual(request.get_header("X-upload"), "required")
			uploads.append(request.data.read())
			response = io.BytesIO()
			response.status = 200
			return response

		# Model identifiers must not be confused with the upload, task or export identifiers.
		for stage, guides in product(("combined", "geometry", "texture"), ((), ("back",), ("left", "right"), ("left", "right", "back"))):
			with self.subTest(stage=stage, guides=guides), tempfile.TemporaryDirectory() as directory:
				folder = Path(directory)
				views = {"front": "front.png", **{side: side + ".jpg" for side in guides}}
				(folder / "job.json").write_text(json.dumps(dict(stage=stage, references=views, faces=50000,
					model="v3.5-20261108", geometry_quality="detailed", quality="detailed", delight=True, keep_uv=True)))
				(folder / "front.png").write_bytes(b"concept")
				(folder / "approved.glb").write_bytes(b"edited model")
				uploads = []
				replies = [dict(upload_grant=dict(upload_url="https://example.invalid/image", required_headers={"X-upload": "required"}, object_key="image"))]
				# Give each side a distinct upload key so swapped views are observable.
				for side in guides:
					(folder / views[side]).write_bytes(side.encode())
					replies.append(dict(upload_grant=dict(upload_url="https://example.invalid/" + side, required_headers={"X-upload": "required"}, object_key=side)))
				if stage == "texture":
					replies.extend([dict(upload_grant=dict(upload_url="https://example.invalid/model", required_headers={"X-upload": "required"}, object_key="approved")),
						dict(task_id="import"), dict(task=dict(status="success", model_ids=["edited"]))])
				replies.extend([dict(task_id="paid"), dict(task=dict(status="success", model_ids=["result"])),
					dict(task_id="export"), dict(task=dict(status="success", export_id="file")), dict(export=dict(download_url="https://example.invalid/export"))])
				with patch.object(studio, "Authorize", return_value=lambda: "offline") as authorize, patch.object(studio, "Connect") as connect, patch.object(studio, "Open", side_effect=Storage):
					send = connect.return_value
					send.side_effect = [dict(structuredContent=data) for data in replies]
					tripo.Run(folder, "studio_submit")
					authorize.assert_called_once_with()
					connect.assert_called_once_with(authorize.return_value)
				calls = {call.args[1]["name"]: call.args[1]["arguments"] for call in send.call_args_list}
				self.assertEqual(calls["tripo_export_model"]["source_model_id"], "result")
				if stage == "texture":
					# Preserve the uploaded mesh's coordinate frame for surface matching.
					self.assertNotIn("export_orientation", calls["tripo_export_model"])
				else:
					# New geometry should face the same camera as the front reference.
					self.assertEqual(calls["tripo_export_model"]["export_orientation"], "-y")
				self.assertEqual(calls["tripo_get_model_export"], dict(export_id="file"))
				self.assertEqual((folder / "model.glb").read_bytes(), model)
				expected = {"front": "image", **{side: side for side in guides}}
				if stage != "texture":
					# Both generation modes use named views without a mesh import or a separate texture purchase.
					self.assertEqual(uploads, [b"concept", *(side.encode() for side in guides)])
					self.assertNotIn("tripo_import_model", calls)
					self.assertNotIn("tripo_texture_model", calls)
					params = calls["tripo_multiview_to_model" if guides else "tripo_image_to_model"]
					options = dict(face_limit=50000, texture=True, geometry_quality="detailed", pbr=True, texture_mode="traditional", texture_quality="detailed", delight=True) if stage == "combined" else dict(face_limit=50000, texture=False)
					self.assertEqual(params, dict(idempotency_key=params["idempotency_key"], family="hd", model_version="v3.5-20261108", **options, **(expected if guides else {"image_key": "image"})))

					# A missing download should recover the paid draft instead of starting a new job.
					(folder / "model.glb").unlink()
					self.assertEqual(studio.ResumeAction(folder), "studio_retrieve")
				else:
					self.assertEqual(uploads, [b"concept", *(side.encode() for side in guides), b"edited model"])
					self.assertEqual(calls["tripo_import_model"]["resource_key"], "approved")
					self.assertTrue(calls["tripo_import_model"]["skip_normalization"])
					params = calls["tripo_texture_model"]
					self.assertEqual(params["source_model_id"], "edited")
					self.assertEqual(params["texture_alignment"], "geometry")
					if guides:
						self.assertEqual(params["images"], expected)
						self.assertNotIn("image_key", params)
						self.assertEqual(json.loads((folder / "uploads.json").read_text())["images"], expected)
					else:
						self.assertEqual(params["image_key"], "image")
						self.assertNotIn("images", params)

	def test_multiview_recovery(self):
		"""Recover an uncertain multi-view purchase with its exact tool and key, without new uploads."""
		# A saved intent alone must never cause a second generation.
		with tempfile.TemporaryDirectory() as directory, patch.object(studio, "Authorize"), patch.object(studio, "Connect"), patch.object(tripo, "Call") as call:
			folder = Path(directory)
			(folder / "job.json").write_text('{"stage":"geometry"}')
			(folder / "uploads.json").write_text('{"images":{"front":"one","left":"two"}}')
			self.assertEqual(studio.ResumeAction(folder), "studio_resume")
			(folder / "tripo_multiview_to_model.key").write_text("original")
			action = studio.ResumeAction(folder)
			self.assertEqual(action, "studio_retrieve")
			call.side_effect = TimeoutError("lookup interrupted")
			with self.assertRaises(TimeoutError):
				tripo.Run(folder, action)
			call.assert_called_once_with(studio.Connect.return_value, "tripo_get_model_task_by_idempotency_key", creation_tool="tripo_multiview_to_model", idempotency_key="original")

	def test_resume_submitted_draft(self):
		"""A submitted draft is still in progress, not a failed or missing purchase."""
		# Resume the accepted task without another upload or generation request.
		with tempfile.TemporaryDirectory() as directory, patch.object(tripo, "Call") as call, patch.object(tripo.time, "sleep") as sleep:
			folder = Path(directory)
			(folder / "tripo_image_to_model.task").write_text("accepted")
			call.side_effect = [dict(task=dict(status=status)) for status in ("submit", "running", "success")]
			self.assertEqual(tripo.Task(None, folder, "tripo_image_to_model")["status"], "success")
			self.assertEqual(sleep.call_count, 2)
			self.assertEqual(call.call_count, 3)
			for request in call.call_args_list:
				# Every poll must address the same receipt.
				self.assertEqual(request.args, (None, "tripo_get_model_task"))
				self.assertEqual(request.kwargs, dict(task_id="accepted"))

	def test_resume_credit_boundary(self):
		"""Import alone does not pay for texturing. A texture intent must only be looked up."""
		# Simulate a lost response, then removal of the key after the retrieval dialog opened.
		with tempfile.TemporaryDirectory() as directory, patch.object(studio, "Authorize"), patch.object(studio, "Connect"), patch.object(tripo, "Call") as call:
			folder = Path(directory)
			(folder / "uploads.json").write_text("{}")
			(folder / "job.json").write_text('{"stage":"texture"}')
			(folder / "tripo_import_model.task").write_text("import")
			self.assertEqual(studio.ResumeAction(folder), "studio_resume")
			key = folder / "tripo_texture_model.key"
			key.write_text("submitted")
			action = studio.ResumeAction(folder)
			self.assertEqual(action, "studio_retrieve")
			key.unlink()
			with self.assertRaises(FileNotFoundError):
				tripo.Run(folder, action)
			call.assert_not_called()
			self.assertFalse(key.exists())
			(folder / "tripo_texture_model.task").write_text("paid")
			self.assertEqual(studio.ResumeAction(folder), "studio_retrieve")
			(folder / "model.glb").touch()
			self.assertEqual(studio.ResumeAction(folder), "local")

	def test_terminal_task_states(self):
		"""A failed, expired or cancelled task must not keep polling or advance to export."""
		# Each terminal response ends the wait immediately.
		with tempfile.TemporaryDirectory() as directory, patch.object(tripo, "Call") as call, patch.object(tripo.time, "sleep", side_effect=AssertionError):
			folder = Path(directory)
			(folder / "tripo_image_to_model.task").write_text("accepted")
			for status in ("fail", "expire", "cancel"):
				call.return_value = dict(task=dict(status=status))
				with self.assertRaisesRegex(RuntimeError, status):
					tripo.Task(None, folder, "tripo_image_to_model")

	def test_cancel_during_submission(self):
		"""Cancel after purchase without losing the receipt or advancing to export."""
		# Simulate a click while the first paid request is already on the wire.
		with tempfile.TemporaryDirectory() as directory, patch.object(tripo, "Call") as call:
			folder = Path(directory)
			signal = folder / "cancel"
			name = "tripo_multiview_to_model"

			def Accepted(*args, **kwargs):
				"""Return a task ID after cancellation was requested."""
				# Studio has already accepted the job.
				signal.touch()
				return {"task_id": "paid"}

			call.side_effect = Accepted
			with patch.object(tripo, "_cancel_path", signal):
				with self.assertRaises(SystemExit):
					tripo.Task(None, folder, name)
				with self.assertRaises(SystemExit):
					tripo.Task(None, folder, "tripo_export_model")
			call.assert_called_once()
			self.assertFalse((folder / "tripo_export_model.key").exists())

			# A fresh worker uses the saved ID, not a second submission.
			call.side_effect = None
			call.return_value = {"task": {"status": "success"}}
			tripo.Task(None, folder, name)
			call.assert_called_with(None, "tripo_get_model_task", task_id="paid")

	def test_lost_response(self):
		"""Recover an ambiguous submission without a second write, then resume by receipt."""
		# A timeout can occur after Studio has charged for the task.
		with tempfile.TemporaryDirectory() as directory, patch.object(tripo, "Call") as call:
			folder = Path(directory)
			name = "tripo_texture_model"
			call.side_effect = [TimeoutError(), {"task": {"task_id": "paid"}}, TimeoutError(), {"task": {"status": "success"}}]
			for _ in range(2):
				with self.assertRaises(TimeoutError):
					tripo.Task(None, folder, name)
			tripo.Task(None, folder, name)
			self.assertEqual([entry.args[1] for entry in call.call_args_list], [name, "tripo_get_model_task_by_idempotency_key", "tripo_get_model_task", "tripo_get_model_task"])
			self.assertEqual(call.call_args_list[1].kwargs["idempotency_key"], call.call_args_list[0].kwargs["idempotency_key"])
			self.assertEqual(call.call_args.kwargs, dict(task_id="paid"))

	def test_empty_receipt(self):
		"""An interrupted receipt write must fall back to the saved key instead of polling an empty task ID."""
		# The key survives, but the receipt was created and never filled.
		with tempfile.TemporaryDirectory() as directory, patch.object(tripo, "Call") as call:
			folder = Path(directory)
			name = "tripo_texture_model"
			(folder / (name + ".key")).write_text("saved")
			(folder / (name + ".task")).write_text("")
			call.side_effect = [{"task": {"task_id": "paid"}}, {"task": {"status": "success"}}]
			tripo.Task(None, folder, name)
			self.assertEqual([entry.args[1] for entry in call.call_args_list], ["tripo_get_model_task_by_idempotency_key", "tripo_get_model_task"])
			self.assertEqual(call.call_args_list[0].kwargs["idempotency_key"], "saved")
			self.assertEqual((folder / (name + ".task")).read_text(), "paid")

	def test_truncated_download(self):
		"""An early end of stream must not publish a model that resume would then import."""
		# The server promises more bytes than it delivers.
		with tempfile.TemporaryDirectory() as directory:
			folder = Path(directory)
			with patch.object(studio, "Open", return_value=Download(b"mod", 5)):
				with self.assertRaises(RuntimeError):
					tripo.Download(folder, "https://example.invalid/test.glb")
			self.assertEqual(list(folder.iterdir()), [])

	def test_resume_without_receipt(self):
		"""A missing receipt must not turn resume into a purchase."""
		# A manifest alone is not evidence of an accepted task.
		with tempfile.TemporaryDirectory() as directory, patch.object(studio, "Authorize") as request:
			folder = Path(directory)
			(folder / "job.json").write_text('{"stage":"geometry"}')
			with self.assertRaises(FileNotFoundError):
				tripo.Run(folder, "studio_resume")
			with self.assertRaises(ValueError):
				tripo.Run(folder, "submit")
			request.assert_not_called()


if __name__ == "__main__":
	# Run only this worker's offline cases.
	unittest.main()
