"""Studio OAuth, connection management and MCP transport. Only explicit Connect opens a browser."""

import base64
import hashlib
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import secrets
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import webbrowser

if __package__:
	from . import studio_credentials as credentials
else:
	# Standalone Blender workers run with -I and cannot import the Blender package itself.
	if __name__ == "__main__":
		sys.path.insert(0, str(Path(__file__).resolve().parent))
	import studio_credentials as credentials


RESOURCE = "https://msapi.tripo3d.ai/mcp"
OAUTH = "https://oauth.tripo3d.ai/oauth2/"
ASSET_SCOPES = "asset:read task:read asset:upload asset:create asset:edit asset:download"
SCOPES = ASSET_SCOPES + " offline_access"
CONNECTION_ACTIONS = ("connect", "disconnect", "disconnect_local", "studio_assets")
CLIENT = "Rylogic Blender Asset Generator"
VERSION = "1.8.2"


def CreationTool(stage, keys):
	"""Identify the paid operation from the saved uploads, including for receipt lookup."""
	# Studio requires the exact original tool name to recover an interrupted submission.
	generate = "tripo_multiview_to_model" if "images" in keys else "tripo_image_to_model"
	return {"combined": generate, "geometry": generate, "texture": "tripo_texture_model"}[stage]


def ResumeAction(folder):
	"""Distinguish local imports and receipt lookups from jobs still needing a paid submission."""
	# A key without a receipt permits a lookup only, never a second purchase.
	if not (folder / "uploads.json").is_file():
		raise ValueError("Choose a Studio job folder containing uploads.json")
	if (folder / "model.glb").is_file():
		return "local"
	stage = json.loads((folder / "job.json").read_text())["stage"]
	tool = CreationTool(stage, json.loads((folder / "uploads.json").read_text()))
	if any((folder / (tool + suffix)).is_file() for suffix in (".key", ".task")):
		return "studio_retrieve"
	return "studio_resume"


def Open(request, stage, timeout=30):
	"""Identify the add-on consistently and report failures without logging credentials or response bodies."""
	# Studio can reject the generic Python client signature before the request reaches OAuth.
	request.add_header("User-Agent", f"Rylogic-Asset-Generator/{VERSION} (Blender add-on; +https://github.com/psryland/rylogic-code)")
	try:
		return urllib.request.urlopen(request, timeout=timeout)
	except urllib.error.HTTPError as error:
		# The stage distinguishes registration failures from account consent and catalogue permissions.
		with error:
			if stage == "Studio refresh" and error.code in (400, 401):
				# A transient network or service failure must not discard a usable connection.
				try:
					detail = json.load(error)
				except ValueError:
					detail = None
				if isinstance(detail, dict) and detail.get("error") in ("invalid_grant", "invalid_client"):
					credentials.Clear()
					raise RuntimeError("Studio access expired or was revoked. Click Connect.") from None
			raise RuntimeError(f"{stage}: HTTP {error.code}") from error


class Callback(BaseHTTPRequestHandler):
	"""Receive only the browser redirect for this invocation."""

	# A browser may open a speculative connection without sending a request.
	timeout = 5

	def log_message(self, format, *args):
		"""Keep authorization codes out of the job log."""
		# BaseHTTPRequestHandler normally logs the entire request URL.
		return

	def do_GET(self):
		"""Validate the callback and return control to Blender."""
		# Ignore unrelated visits, including a favicon request.
		url = urllib.parse.urlsplit(self.path)
		params = urllib.parse.parse_qs(url.query)
		if url.path != "/callback" or params.get("state") != [self.server.state]:
			self.send_error(400)
			return

		# Never echo query parameters or provider error details into HTML.
		self.server.result = params
		self.send_response(200)
		self.send_header("Content-Type", "text/plain")
		self.send_header("Cache-Control", "no-store")
		self.end_headers()
		self.wfile.write(b"Return to Blender for the Studio connection status.")


def SignIn():
	"""Ask the user for one renewable Studio grant using a loopback PKCE callback."""
	# Bind the loopback callback before registering its exact ephemeral address.
	with HTTPServer(("127.0.0.1", 0), Callback) as server:
		redirect = f"http://127.0.0.1:{server.server_port}/callback"
		registration = dict(client_name=CLIENT, redirect_uris=[redirect], token_endpoint_auth_method="none",
			grant_types=["authorization_code", "refresh_token"], response_types=["code"], scope=SCOPES)
		request = urllib.request.Request(OAUTH + "register", json.dumps(registration).encode(), {"Content-Type": "application/json"})
		with Open(request, "Client registration") as response:
			client_id = json.load(response)["client_id"]

		# Only the challenge leaves the worker before the user approves the browser sign-in.
		verifier = secrets.token_urlsafe(48)
		challenge = base64.urlsafe_b64encode(hashlib.sha256(verifier.encode()).digest()).decode().rstrip("=")
		server.state = secrets.token_urlsafe(32)
		server.result = None
		params = dict(client_id=client_id, redirect_uri=redirect, response_type="code", state=server.state, scope=SCOPES,
			code_challenge=challenge, code_challenge_method="S256", resource=RESOURCE)
		print("Review Studio permissions in your browser.", flush=True)
		if not webbrowser.open(OAUTH + "auth?" + urllib.parse.urlencode(params)):
			raise RuntimeError("Could not open the default browser")
		server.timeout = 1
		deadline = time.monotonic() + 180
		while server.result is None:
			if time.monotonic() >= deadline:
				raise TimeoutError("Studio sign-in timed out")
			server.handle_request()
		if "error" in server.result or len(server.result.get("code", [])) != 1:
			raise RuntimeError("Studio authorization declined or failed")

		# The browser code is single-use and never leaves this worker except for the token exchange.
		return client_id, Exchange(client_id, redirect_uri=redirect, grant_type="authorization_code", code=server.result["code"][0], code_verifier=verifier)


def Exchange(client_id, **params):
	"""Exchange a code or refresh token and persist only the latest renewable credential."""
	# A refresh can rotate the token or keep the current one. Never expand the approved permissions.
	payload = urllib.parse.urlencode(dict(client_id=client_id, resource=RESOURCE, **params)).encode()
	stage = "Studio refresh" if "refresh_token" in params else "Token exchange"
	started = time.monotonic()
	with Open(urllib.request.Request(OAUTH + "token", payload), stage) as response:
		grant = json.load(response)
	granted = set(grant.get("scope", SCOPES).split())
	if not set(ASSET_SCOPES.split()) <= granted <= set(SCOPES.split()):
		raise RuntimeError("Unexpected Studio permissions. Check the connection.")
	refresh = grant.get("refresh_token", params.get("refresh_token"))
	if not refresh:
		raise RuntimeError("Studio did not grant offline access. Click Connect to authorize again.")
	if refresh != params.get("refresh_token"):
		credentials.Save(client_id, refresh)
	return grant["access_token"], started + int(grant["expires_in"])


def Authorize(*, interactive=False):
	"""Supply worker-local access tokens without silently switching accounts or replaying requests."""
	# Read and rotate under one lock. Only Connect may register a new client.
	with credentials.Locked():
		saved = credentials.Read()
		if saved:
			client_id, refresh = saved
			token, expires = Exchange(client_id, grant_type="refresh_token", refresh_token=refresh)
		elif interactive:
			client_id, (token, expires) = SignIn()
		else:
			raise RuntimeError("Click Connect before starting a Studio job.")

	def Access():
		"""Renew before a long-running job sends its next MCP request."""
		# Read the latest rotated credential, not one cached by an earlier worker.
		nonlocal token, expires
		if time.monotonic() >= expires - 30:
			with credentials.Locked():
				current = credentials.Read()
				if not current or current[0] != client_id:
					raise RuntimeError("Studio connection changed. Resume with the original account.")
				token, expires = Exchange(client_id, grant_type="refresh_token", refresh_token=current[1])
		return token

	return Access


def Disconnect(online):
	"""Revoke the renewable grant and always remove the local connection."""
	# Serialize with refresh so no worker can write a rotated token back after disconnect.
	with credentials.Locked():
		try:
			# Even an unreadable grant must be removable from the panel.
			saved = credentials.Read()
			if not saved:
				return
			client_id, refresh = saved

			# A public client identifies itself without a client secret.
			if not online:
				raise RuntimeError("Blender online access is disabled")
			payload = urllib.parse.urlencode(dict(client_id=client_id, token=refresh, token_type_hint="refresh_token")).encode()
			with Open(urllib.request.Request(OAUTH + "revoke", payload), "Studio revocation") as response:
				if response.geturl() != OAUTH + "revoke" or response.status != 200:
					raise RuntimeError("Unexpected revocation response")
		except (OSError, RuntimeError, ValueError) as error:
			raise RuntimeError(f"Disconnected locally. Revocation not confirmed ({error}). Revoke under Tripo > Authorized apps.") from None
		finally:
			credentials.Clear()


def ReadResult(response, request_id):
	"""Read a matching JSON-RPC response from JSON or a Streamable HTTP event stream."""
	# SSE streams can stay open after the result and carry unrelated notifications.
	if response.headers.get_content_type() == "text/event-stream":
		lines = []
		for raw in response:
			line = raw.decode().rstrip("\r\n")
			if line.startswith("data:"):
				lines.append(line[5:].lstrip())
			if not line and lines:
				message = json.loads("\n".join(lines))
				lines.clear()
				if message.get("id") == request_id:
					break
		else:
			raise RuntimeError("Studio closed the stream before returning the result")
	else:
		message = json.load(response)
	if message.get("id") != request_id or "error" in message:
		raise RuntimeError(f"Studio rejected MCP request {request_id}: {message.get('error', {}).get('code', 'invalid response')}")

	return message["result"]


def Connect(access):
	"""Return a JSON-RPC sender bound to one negotiated Studio session."""
	# Use a fresh request sequence for each worker.
	versions = ("2025-11-25", "2025-06-18", "2025-03-26")
	headers = {"Content-Type": "application/json", "Accept": "application/json, text/event-stream"}
	session_id = None
	sequence = 0

	def Send(method, params):
		"""Keep the bearer token and optional session identifier on the Studio origin."""
		# The session identifier comes from the initialization response only.
		nonlocal session_id, sequence

		# A notification expects an HTTP acknowledgement, not a JSON-RPC response.
		message = dict(jsonrpc="2.0", method=method, params=params)
		if method != "notifications/initialized":
			sequence += 1
			message["id"] = sequence
		request = urllib.request.Request(RESOURCE, json.dumps(message).encode(), headers)
		request.add_unredirected_header("Authorization", "Bearer " + access())
		if session_id:
			request.add_unredirected_header("Mcp-Session-Id", session_id)
		with Open(request, method) as response:
			if response.geturl() != RESOURCE:
				raise RuntimeError("Unexpected Studio redirect")
			if method == "initialize":
				session_id = response.headers.get("Mcp-Session-Id")
			if "id" in message:
				return ReadResult(response, sequence)

	# Offer the newest supported revision and use the server's selection on every subsequent request.
	info = Send("initialize", dict(protocolVersion=versions[0], capabilities={}, clientInfo=dict(name=CLIENT, version=VERSION)))
	version = info["protocolVersion"]
	if version not in versions:
		raise RuntimeError(f"Unsupported Studio MCP protocol version: {version!r}")
	headers["MCP-Protocol-Version"] = version
	Send("notifications/initialized", {})
	return Send


def Schemas(access):
	"""List tool definitions without invoking any tool."""
	# A missing tool is not proof that the service lacks a feature.
	Send = Connect(access)
	tools = {}
	cursor = None
	seen = set()
	while True:
		page = Send("tools/list", {"cursor": cursor} if cursor else {})
		for tool in page["tools"]:
			tools[tool["name"]] = tool["inputSchema"]
		cursor = page.get("nextCursor")
		if not cursor:
			return tools
		if cursor in seen:
			raise RuntimeError("Studio repeated a tool catalogue cursor")
		seen.add(cursor)


def Report(folder, tools):
	"""Report advertised inputs separately from the untested geometry round-trip."""
	# Report literal field names only. An upload grant returns an object key, not necessarily a texture-ready source_model_id.
	expected = {
		"tripo_create_image_upload_grant": ("size_bytes", "content_type"),
		"tripo_image_to_model": ("image_key",),
		"tripo_multiview_to_model": ("front", "left", "right", "back"),
		"tripo_create_model_upload_grant": ("size_bytes", "format"),
		"tripo_import_model": ("resource_key", "skip_normalization"),
		"tripo_texture_model": ("source_model_id",),
		"tripo_export_model": ("format",),
	}
	missing = []
	for name, fields in expected.items():
		if name not in tools:
			missing.append(name)
		else:
			missing.extend(f"{name}.{field}" for field in fields if field not in tools[name].get("properties", {}))
	texture = tools.get("tripo_texture_model", {}).get("properties", {})
	if not any(key in texture for key in ("image_key", "images", "image")):
		missing.append("tripo_texture_model reference field")

	# Listing a tool proves neither write access nor a compatible chain of inputs.
	filename = "studio-asset-tools.json"
	(folder / filename).write_text(json.dumps(tools, indent=2))
	summary = "Not visible or unconfirmed: " + ", ".join(missing) if missing else "Expected field names visible."
	print(f"{len(tools)} tools in {filename}. No jobs submitted. Edited GLB + reference image and unchanged geometry remain unverified. {summary}")
	print(f"Saved {len(tools)} tool definitions.")


if __name__ == "__main__":
	# Never print OAuth response bodies, callback URLs or traceback locals.
	try:
		_, folder, action = sys.argv
		if action in ("disconnect", "disconnect_local"):
			Disconnect(action == "disconnect")
			print("Disconnected.")
		elif action == "connect":
			Connect(Authorize(interactive=True))
			print("Studio connection verified.")
		elif action == "studio_assets":
			Report(Path(folder), Schemas(Authorize()))
		else:
			raise ValueError("Unknown Studio check")
	except (OSError, ValueError, KeyError, RuntimeError, TypeError) as error:
		sys.exit(f"Studio: {error}")
