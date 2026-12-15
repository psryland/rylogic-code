using System;
using System.Collections.Generic;
using System.IO;

namespace Rylogic.Audio.Authoring;

/// <summary>A change to the set of sound IDs that code which names sounds may need to follow.</summary>
public enum ESoundChange
{
	/// <summary>A sound was added to the catalog.</summary>
	Added,

	/// <summary>A sound's ID changed from 'Id' to 'NewId'.</summary>
	Renamed,

	/// <summary>A sound was removed from the catalog.</summary>
	Deleted,
}

/// <summary>One logged sound ID change. 'NewId' is set only for <see cref="ESoundChange.Renamed"/>.</summary>
public sealed record SoundChangeEntry
{
	/// <summary>When the change was made, in UTC.</summary>
	public required DateTimeOffset Time { get; init; }

	/// <summary>The kind of change.</summary>
	public required ESoundChange Change { get; init; }

	/// <summary>The sound ID the change applies to; for a rename, the old ID.</summary>
	public required string Id { get; init; }

	/// <summary>The new ID of a renamed sound.</summary>
	public string? NewId { get; init; }
}

/// <summary>
/// A version-controlled log of sound ID changes made in the authoring tools, so that whoever maintains the project's code can see which sounds were
/// added, renamed or deleted and update the code that names them. The tools only append entries; the reader removes entries once it has handled them.
/// </summary>
public static class SoundChangeLog
{
	/// <summary>The instruction written at the top of the log, so a reader that opens the file knows how to use it.</summary>
	public const string Note = "Sound ID changes made in the audio authoring tool. Update the code that names these sound IDs, then delete the handled entries.";

	/// <summary>The JSON shape of the log file.</summary>
	private sealed class FileData
	{
		public int Schema { get; set; } = 1;
		public string Note { get; set; } = SoundChangeLog.Note;
		public List<SoundChangeEntry> Changes { get; set; } = [];
	}

	/// <summary>The entries in the log at 'path', oldest first. A missing file is an empty log.</summary>
	public static IReadOnlyList<SoundChangeEntry> Read(string path)
	{
		// The log is deleted or emptied once every change is handled, possibly while the tool runs, so a missing file is normal.
		// Open it directly rather than checking first, so a deletion between the check and the open cannot fail the read.
		FileData data;
		try
		{
			data = AuthoringJson.Read<FileData>(path);
		}
		catch (Exception ex) when (ex is FileNotFoundException or DirectoryNotFoundException)
		{
			return [];
		}
		if (data.Schema != 1)
			throw new InvalidDataException($"'{path}' must be a schema 1 sound change log.");

		return data.Changes;
	}

	/// <summary>Add 'entry' to the end of the log at 'path', creating the file if needed.</summary>
	public static void Append(string path, SoundChangeEntry entry)
	{
		// Rewrite the whole file, keeping the entries a reader has not yet handled
		var changes = new List<SoundChangeEntry>(Read(path)) { entry };
		AuthoringJson.Write(path, new FileData { Changes = changes });
	}
}
