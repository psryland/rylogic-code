"""A bounded JSON-line preview session; send configuration changes once and sample phases without resending the rig."""

import json
import queue
import subprocess
import tempfile
import threading


class Client:
	"""Own one configured preview subprocess. The caller supplies its command and response deadline in seconds."""

	def __init__(self, command: list[str], timeout_s: float):
		"""Start the tool with private pipes, retaining stderr for diagnostics."""
		# Keep pipe I/O on a worker thread so a crashed or incompatible tool cannot block Blender indefinitely.
		self.timeout_s = timeout_s
		self.configuration = None
		self.responses = queue.Queue()
		self.requests = queue.Queue()
		self.error_output = ""
		self.errors = tempfile.TemporaryFile(mode="w+t", encoding="utf-8")
		try:
			# No shell is involved; file paths and arguments remain separate.
			self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.errors, text=True, encoding="utf-8", creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
		except OSError:
			# The stderr file belongs to this failed construction.
			self.errors.close()
			raise
		self.worker = threading.Thread(target=self._Exchange, daemon=True)
		self.worker.start()

	def _Exchange(self):
		"""Keep both potentially blocking pipe operations off Blender's main thread."""
		# A worker that hangs before reading stdin can block a large rig write, not just the response read.
		try:
			# Requests are serialized; one response belongs to exactly one request.
			while (line := self.requests.get()) is not None:
				# Compact JSON has one complete request and one flushed response per line.
				self.process.stdin.write(line)
				self.process.stdin.flush()
				response = self.process.stdout.readline()
				self.responses.put(response or None)
				if not response:
					# EOF is terminal; no future write can recover this worker.
					return
		except (OSError, ValueError) as error:
			# Queue the pipe diagnostic rather than losing it on a background thread.
			self.responses.put(error)
		finally:
			# The pipe owner closes stdin, avoiding a main-thread wait for its write lock.
			try:
				# Normal shutdown makes the native read loop exit.
				self.process.stdin.close()
			except OSError:
				# A failed or killed child may already have closed its pipe.
				pass

	def Request(self, request: dict) -> dict:
		"""Sample the caller's complete current configuration; return a successful native response or raise ValueError with its diagnostic."""
		# Compare the caller's complete inputs, including live rig limits and target/tool changes, before reusing the native configuration.
		fields = ("rig", "gait", "activity", "target", "tool")
		configuration = {name: request[name] for name in fields if name in request}
		signature = json.dumps(configuration, separators=(",", ":"), sort_keys=True, allow_nan=False)
		sampling = {name: value for name, value in request.items() if name not in fields}
		if signature != self.configuration:
			# Configuration and its first sample share one round trip; optional fields disappear when omitted from this replacement.
			sampling["configuration"] = configuration

		# Keep the operation request/response ordered; Blender calls it only from its main thread.
		try:
			# Compact JSON avoids extra lines in the pipe protocol.
			self.requests.put(json.dumps(sampling, separators=(",", ":"), allow_nan=False) + "\n")
			line = self.responses.get(timeout=self.timeout_s)
			if isinstance(line, (OSError, ValueError)):
				# Preserve a write failure or closed-pipe diagnostic from the exchange thread.
				raise OSError(str(line))
			if line is None:
				# stderr may contain loader failures or assertion details, rather than a JSON response.
				self.Close()
				raise ValueError("Native preview exited" + self._FailureDetails())
			response = json.loads(line)
		except queue.Empty as error:
			# A response deadline is an editor interaction limit, not a runtime animation limit.
			self.Close()
			raise ValueError(f"Native preview did not respond within {self.timeout_s:g} seconds") from error
		except (OSError, json.JSONDecodeError) as error:
			# An incompatible executable must not leave the editor presenting a stale pose as current.
			self.Close()
			raise ValueError(f"Native preview communication failed: {error}" + self._FailureDetails()) from error
		if not isinstance(response, dict) or type(response.get("success")) is not bool:
			# A different executable's valid JSON is still not this protocol.
			self.Close()
			raise ValueError("Native preview returned an invalid response")
		if not response["success"]:
			# A sampling failure may follow configuration acceptance; force a complete replacement on the next request.
			self.configuration = None
			raise ValueError(response.get("error", "Native preview returned an invalid response"))
		self.configuration = signature
		return response

	def _FailureDetails(self) -> str:
		"""Describe the selected executable and its final native diagnostic after shutdown."""
		# A broken input pipe can race ahead of stderr; Close reaps the process before retaining its complete error output.
		details = f"\nExecutable: {self.process.args[0]}\nExit code: {self.process.returncode}"
		if self.error_output.strip():
			# Native startup errors, such as an unsupported command-line mode, explain why the pipe closed.
			details += "\n" + self.error_output.strip()
		return details

	def Close(self):
		"""Close the owned worker, including a worker that stopped responding."""
		# Closing stdin normally lets the native request loop exit without terminating it.
		if self.errors.closed:
			# Cleanup may be requested after a communication failure already closed the process.
			return
		self.requests.put(None)
		self.worker.join(timeout=2)
		if self.worker.is_alive():
			# A blocked write or read ends when its owned process is terminated.
			self.process.kill()
		try:
			# Give the private worker a short shutdown window before forcing its cleanup.
			self.process.wait(timeout=2)
		except subprocess.TimeoutExpired:
			# Only this client's child process is terminated.
			self.process.kill()
			self.process.wait()
		self.worker.join(timeout=2)
		self.process.stdout.close()
		self.errors.seek(0)
		self.error_output = self.errors.read()
		self.errors.close()
