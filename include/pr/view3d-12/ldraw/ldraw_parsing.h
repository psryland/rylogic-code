//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/ldraw/ldraw.h"
#include "pr/view3d-12/ldraw/ldraw_object.h"
#include "pr/view3d-12/model/model_generator.h"

namespace pr::rdr12::ldraw
{
	// Error codes for parsing failures
	enum class EParseError
	{
		UnknownError,
		UnknownKeyword,
		NotFound,
		InvalidValue,
		IndexOutOfRange,
		TooLarge,
		DataMissing,
		UnexpectedToken,
	};
	constexpr std::string_view ToString(EParseError code)
	{
		switch (code)
		{
			case EParseError::UnknownError: return "Unknown error";
			case EParseError::UnknownKeyword: return "Unknown Keyword";
			case EParseError::NotFound: return "Item not found";
			case EParseError::InvalidValue: return "Value is invalid";
			case EParseError::IndexOutOfRange: return "Index out of range";
			case EParseError::TooLarge: return "Object data size is too large";
			case EParseError::DataMissing: return "Data is missing";
			case EParseError::UnexpectedToken: return "Unexpected token";
			default: throw std::runtime_error("Unknown error code");
		}
	}

	// A location in a source file
	struct Location
	{
		std::filesystem::path m_filepath;
		int64_t m_filesize = {};
		int64_t m_offset = {};
		int m_column = {};
		int m_line = {};
	};

	// The results of parsing ldr script
	struct ParseResult
	{
		using ObjectLookup = std::unordered_map<size_t, LdrObject const*>;
		using CommandBuf = pr::byte_data<16>;

		ObjectCont m_objects; // Reference to the objects container to fill
		CommandBuf m_commands; // A buffer of Ldraw commands (todo: replace 'm_cam' with these)
		mutable ObjectLookup m_cache; // A cache of name hashes to object pointers for faster lookups

		ParseResult();
		void reset();
		size_t count() const;
		LdrObjectPtr operator[](size_t index) const;
		LdrObject const* lookup(std::string_view full_name) const;
		LdrObject* lookup(std::string_view full_name);
		explicit operator bool() const;
	};

	// Progress update event args
	struct ParsingProgressEventArgs :CancelEventArgs
	{
		// The context id for the source
		Guid m_context_id;

		// The parse result that objects are being added to
		ParseResult const* m_result;

		// The current location in the source
		Location m_loc;

		// True if parsing is complete (i.e. last update notification)
		bool m_complete;

		ParsingProgressEventArgs(Guid const& context_id, ParseResult const& result, Location const& loc, bool complete)
			:m_context_id(context_id)
			, m_result(&result)
			, m_loc(loc)
			, m_complete(complete)
		{
		}
	};

	// Parse error event args
	struct ParseErrorEventArgs
	{
		// Error message
		std::string m_msg;

		// Script error code
		ldraw::EParseError m_code;

		// The filepath of the source that contains the error (if there is one)
		ldraw::Location m_loc;

		ParseErrorEventArgs()
			: ParseErrorEventArgs({}, ldraw::EParseError::UnknownError, {})
		{
		}
		ParseErrorEventArgs(std::string_view msg, ldraw::EParseError code, ldraw::Location const& loc)
			: m_msg(msg)
			, m_code(code)
			, m_loc(loc)
		{
		}
	};

	// Callback function type used during script parsing
	// 'bool function(Guid context_id, ParseResult& out, Location const& loc, bool complete)'
	// Returns 'true' to continue parsing, false to abort parsing.
	using ParseProgressCB = StaticCB<bool, Guid const&, ParseResult const&, Location const&, bool>;
	using ReportErrorCB = StaticCB<void, EParseError, Location const&, std::string_view>;
	using ParseEnumIdentCB = int64_t(*)(std::string_view);

	// Interface for parsing Ldraw script data
	struct IReader
	{
		// DOM:
		// - A nested tree of sections.
		// - Each section has a keyword identifier
		// - Sections either contain data, or nested sections, not both
		// - FindKeyword is not supported because this requires random access.
		//   The reader is intended to handle streamed data.
		// - Don't assume that 'ReportError' throws an exception.
		// - Strings/Identifiers:
		//    Strings are UTF8, that means a first byte with '10xxxxxx' is invalid.
		//    This can be used for string length. Each '10xxxxxx' contributes 6 bits to the string length.
		//    The first byte that doesn't match this pattern is the first UTF-8 character code.
		// - Style suggestion:
		//    for (int kw; reader.NextKeyword(kw);) switch (kw)
		//    {
		//        case rdr12::ldraw::HashI("Radius"): radius = reader.Vector2f(); break;
		//        case rdr12::ldraw::HashI("Depth"): depth = reader.Int<int>() != 0; break;
		//    }
		IReader(ReportErrorCB report_error_cb = nullptr, ParseProgressCB progress_cb = nullptr, IPathResolver const& resolver = PathResolver::Instance())
			: ReportError(!!report_error_cb ? report_error_cb : ReportErrorCB{ nullptr, &ReportErrorDefaultCB })
			, Progress(!!progress_cb ? progress_cb : ParseProgressCB{ nullptr , &ParseProgressDefaultCB })
			, PathResolver(resolver)
		{
		}
		virtual ~IReader() = default;

		// Error handling
		ReportErrorCB ReportError;

		// Progress handling
		ParseProgressCB Progress;

		// Path resolver
		IPathResolver const& PathResolver;

		// Get/Set the current location in the source
		virtual Location const& Loc() const = 0;

		// Move into a nested section
		virtual void PushSection() = 0;

		// Leave the current nested section
		virtual void PopSection() = 0;

		// True when the current position has reached the end of the current section
		virtual bool IsSectionEnd() = 0;

		// True when the source is exhausted
		virtual bool IsSourceEnd() = 0;

		// RAII section scope. Use this if a section contains nested keywords
		Scope<void> SectionScope()
		{
			return Scope<void>(
				[this] { PushSection(); },
				[this] { PopSection(); });
		}

		// Get the next keyword within the current section. Returns false if at the end of the section
		template <typename TKeyword> bool NextKeyword(TKeyword& kw)
		{
			auto kw_int = 0;
			if (!NextKeywordImpl(kw_int)) return false;
			kw = static_cast<TKeyword>(kw_int);
			return true;
		}

		// Read an identifier from the current section
		template <typename StrType> StrType Identifier(bool incl_dot = false)
		{
			auto s = IdentifierImpl(incl_dot);
			if constexpr (std::is_same_v<StrType, string32>)
				return s;
			else
				return StrType(std::begin(s), std::end(s));
		}

		// Read a string from the current section
		template <typename StrType> StrType String(char escape_char = 0)
		{
			auto s = str::Quotes(StringImpl(escape_char), false);
			if constexpr (std::is_same_v<StrType, string32>)
				return s;
			else
				return StrType(std::begin(s), std::end(s));
		}

		// Read an integer value.
		// IMPORTANT: The template type IntType drives the binary read width: BinaryReader::IntImpl
		// consumes exactly sizeof(IntType) bytes from the stream. The text reader ignores the byte
		// count and simply parses the next integer literal. When reading binary payloads that were
		// written at a specific width (e.g. *Faces uint16_t indices), the IntType MUST match the
		// payload width — using a wider IntType to "uniformly range-check" the value will silently
		// misalign the binary stream.
		template <std::integral IntType> IntType Int(int radix = 10)
		{
			return static_cast<IntType>(IntImpl(sizeof(IntType), radix));
		}

		// Read a floating point value
		template <std::floating_point FloatType> FloatType Real()
		{
			return static_cast<FloatType>(RealImpl(sizeof(FloatType)));
		}

		// Read an enumeration value as type 'TEnum'
		template <ReflectedEnum TEnum> TEnum Enum()
		{
			static ParseEnumIdentCB parse = [](std::string_view str) { return static_cast<int64_t>(pr::Enum<TEnum>::Parse(str, false)); };
			auto value = EnumImpl(sizeof(TEnum), parse);
			return static_cast<TEnum>(value);
		}
		template <typename TEnum> requires (!ReflectedEnum<TEnum> && requires (TEnum t) { { To<TEnum>(std::declval<std::string_view>()) } -> std::convertible_to<TEnum>; })
		TEnum Enum()
		{
			static ParseEnumIdentCB parse = [](std::string_view str) { return static_cast<int64_t>(To<TEnum>(str)); };
			auto value = EnumImpl(sizeof(TEnum), parse);
			return static_cast<TEnum>(value);
		}

		// Read a boolean value
		bool Bool()
		{
			return BoolImpl();
		}

		// Read floating point vectors
		v2 Vector2f()
		{
			double value[2];
			RealsImpl(sizeof(float), value);
			return v2{ static_cast<float>(value[0]), static_cast<float>(value[1]) };
		}
		v3 Vector3f()
		{
			double value[3];
			RealsImpl(sizeof(float), value);
			return v3{ static_cast<float>(value[0]), static_cast<float>(value[1]), static_cast<float>(value[2]) };
		}
		v4 Vector4f()
		{
			double value[4];
			RealsImpl(sizeof(float), value);
			return v4{ static_cast<float>(value[0]), static_cast<float>(value[1]), static_cast<float>(value[2]), static_cast<float>(value[3]) };
		}

		// Read integer vectors
		iv2 Vector2i(int radix = 10)
		{
			int64_t value[2];
			IntsImpl(sizeof(int), value, radix);
			return iv2{ static_cast<int>(value[0]), static_cast<int>(value[1]) };
		}
		iv3 Vector3i(int radix = 10)
		{
			int64_t value[3];
			IntsImpl(sizeof(int), value, radix);
			return iv3{ static_cast<int>(value[0]), static_cast<int>(value[1]), static_cast<int>(value[2]) };
		}
		iv4 Vector4i(int radix = 10)
		{
			int64_t value[4];
			IntsImpl(sizeof(int), value, radix);
			return iv4{ static_cast<int>(value[0]), static_cast<int>(value[1]), static_cast<int>(value[2]), static_cast<int>(value[3]) };
		}

		// Read matrix types
		m3x3 Matrix3x3()
		{
			double value[9];
			RealsImpl(sizeof(float), value);
			return m3x3{
				v4(static_cast<float>(value[0]), static_cast<float>(value[1]), static_cast<float>(value[2]), 0.0f),
				v4(static_cast<float>(value[3]), static_cast<float>(value[4]), static_cast<float>(value[5]), 0.0f),
				v4(static_cast<float>(value[6]), static_cast<float>(value[7]), static_cast<float>(value[8]), 0.0f),
			};
		}
		m4x4 Matrix4x4()
		{
			double value[16];
			RealsImpl(sizeof(float), value);
			return m4x4{
				v4(static_cast<float>(value[ 0]), static_cast<float>(value[ 1]), static_cast<float>(value[ 2]), static_cast<float>(value[ 3])),
				v4(static_cast<float>(value[ 4]), static_cast<float>(value[ 5]), static_cast<float>(value[ 6]), static_cast<float>(value[ 7])),
				v4(static_cast<float>(value[ 8]), static_cast<float>(value[ 9]), static_cast<float>(value[10]), static_cast<float>(value[11])),
				v4(static_cast<float>(value[12]), static_cast<float>(value[13]), static_cast<float>(value[14]), static_cast<float>(value[15])),
			};
		}

		// Reads a transform accumulatively. 'o2w' must be a valid initial transform
		m4x4& Transform(m4x4& o2w, bool& affine);

		// Get the next keyword within the current section. Returns false if at the end of the section
		virtual bool NextKeywordImpl(int& kw) = 0;

		// Read an identifier from the current section. Leading '10xxxxxx' bytes are the length (in bytes). Default length is the full section
		virtual string32 IdentifierImpl(bool incl_dot) = 0;

		// Read a utf8 string from the current section. Leading '10xxxxxx' bytes are the length (in bytes). Default length is the full section
		virtual string32 StringImpl(char escape_char = 0) = 0;

		// Read an integral value from the current section
		virtual int64_t IntImpl(int byte_count, int radix) = 0;

		// Read a dense sequence of integral values while preserving the encoded scalar width.
		virtual void IntsImpl(int byte_count, std::span<int64_t> values, int radix)
		{
			for (auto& value : values)
				value = IntImpl(byte_count, radix);
		}

		// Read a floating point value from the current section
		virtual double RealImpl(int byte_count) = 0;

		// Read a dense sequence of floating-point values while preserving the encoded scalar width.
		virtual void RealsImpl(int byte_count, std::span<double> values)
		{
			for (auto& value : values)
				value = RealImpl(byte_count);
		}

		// Read an enum value from the current section. Text readers will read an identifier and use 'parse'. Binary reader will read an integer value.
		virtual int64_t EnumImpl(int byte_count, ParseEnumIdentCB parse) = 0;

		// Read a boolean value from the current section
		virtual bool BoolImpl() = 0;

		// A helper for debug messages to show the last read keyword
		virtual string32 LastKeywordString() const = 0;

		// Defaults for callbacks
		static bool __stdcall ParseProgressDefaultCB(void*, Guid const&, ParseResult const&, Location const&, bool) { return true; }
		static void __stdcall ReportErrorDefaultCB(void*, EParseError, Location const&, std::string_view) {}
	};

	// Parse the ldr script in 'reader' adding the results to 'out'.
	// This function can be called from any thread (main or worker) and may be called concurrently by multiple threads.
	// There is synchronisation in the renderer for creating/allocating models. The calling thread must control the
	// life-times of the script reader, the parse output, and the 'store' container it refers to.
	ParseResult Parse(
		Renderer& rdr,                      // The renderer to create models for
		IReader& reader,                    // The source of the script
		Guid const& context_id = GuidZero,  // The context id to assign to each created object
		std::stop_token stop_token = {});   // Token to signal cancellation
	ParseResult Parse(
		Renderer& rdr,                      // The renderer to create models for
		std::string_view ldr_script,        // The source of the script
		Guid const& context_id = GuidZero,  // The context id to assign to each created object
		std::stop_token stop_token = {});       // Token to signal cancellation
	ParseResult Parse(
		Renderer& rdr,                      // The renderer to create models for
		std::wstring_view ldr_script,       // The source of the script
		Guid const& context_id = GuidZero,  // The context id to assign to each created object
		std::stop_token stop_token = {});   // Token to signal cancellation
	ParseResult Parse(
		Renderer& rdr,                     // The renderer to create models for
		std::span<std::byte const> data,   // The binary source of the script
		Guid const& context_id = GuidZero, // The context id to assign to each created object
		std::stop_token stop_token = {});  // Token to signal cancellation
	ParseResult ParseFile(
		Renderer& rdr,                      // The renderer to create models for
		std::filesystem::path ldr_filepath, // The source of the script
		Guid const& context_id = GuidZero,  // The context id to assign to each created object
		std::stop_token stop_token = {});   // Token to signal cancellation

	// Create an ldr object from creation data.
	LdrObjectPtr Create(
		Renderer& rdr,                      // The reader to create models for
		ELdrObject type,                    // Object type
		MeshCreationData const& cdata,      // Model creation data
		Guid const& context_id = GuidZero); // The context id to assign to the object

	// Create an ldr object from a p3d model.
	// 'opts' carries import settings such as the texture resolver, and may be null.
	LdrObjectPtr CreateP3D(
		Renderer& rdr,                             // The reader to create models for
		ELdrObject type,                           // Object type
		std::filesystem::path const& p3d_filepath, // Model filepath
		ModelGenerator::CreateOptions const* opts = nullptr, // Import options
		Guid const& context_id = GuidZero);        // The context id to assign to the object
	LdrObjectPtr CreateP3D(
		Renderer& rdr,                       // The reader to create models for
		ELdrObject type,                     // Object type
		std::span<std::byte const> p3d_data, // The length of the data pointed to by 'p3d_data'
		ModelGenerator::CreateOptions const* opts = nullptr, // Import options
		Guid const& context_id = GuidZero);  // The context id to assign to the object

	// Consume a prepared scene on the render owner, with the same hierarchy and pose as a stream import.
	LdrObjectPtr CreateP3D(Renderer& rdr, ELdrObject type, geometry::p3d::Scene& scene, ModelGenerator::CreateOptions const* opts, Guid const& context_id);

	// Create an instance of an existing ldr object.
	LdrObjectPtr CreateInstance(
		LdrObject const* existing);         // The existing object whose model the instance will use.

	// Callback function for editing a dynamic model
	// This callback is intentionally low level, providing the whole model for editing.
	// Remember to update the bounding box, vertex and index ranges, and regenerate nuggets.
	using EditObjectCB = StaticCB<void, Model*, Renderer&>;

	// Create an ldr object using a callback to populate the model data.
	// Objects created by this method will have dynamic usage and are suitable for updating every frame via the 'Edit' function.
	LdrObjectPtr CreateEditCB(
		Renderer& rdr,                      // The reader to create models for
		ELdrObject type,                    // Object type
		int vcount,                         // The number of verts to create the model with
		int icount,                         // The number of indices to create the model with
		int ncount,                         // The number of nuggets to create the model with
		EditObjectCB edit_cb,               // The callback function, called after the model is created, to populate the model data
		Guid const& context_id = GuidZero); // The context id to assign to the object

	// Modify the geometry of an LdrObject
	void Edit(Renderer& rdr, LdrObject* object, EditObjectCB edit_cb);

	// Update 'object' with info from 'desc'. 'keep' describes the properties of 'object' to update
	void Update(Renderer& rdr, LdrObject* object, IReader& reader, EUpdateObject flags);

	// Remove all objects from 'objects' that have a context id matching one in 'incl' and not in 'excl'
	// If 'incl' is empty, all are assumed included. If 'excl' is empty, none are assumed excluded.
	// 'excl' is considered after 'incl' so if any context ids are in both arrays, they will be excluded.
	void Remove(ObjectCont& objects, std::span<Guid const> incl, std::span<Guid const> excl);

	// Remove 'obj' from 'objects'
	void Remove(ObjectCont& objects, LdrObject* obj);

	// Copy properties from 'src' to 'out' based on 'fields'
	void CopyCamera(Camera const& src, ECamField fields, Camera& out);

	// Convert a model tree into a tree of LdrObjects. 'tree' must contain every root of the model because 'root' is replaced, not extended.
	// A single root becomes 'root' itself; several roots become children of 'root', which then has no model.
	void ModelTreeToLdr(LdrObject* root, std::span<ModelTreeNode const> tree);

	// Generate a scene that demos the supported object types and modifiers.
	pr::ldraw::textbuf CreateDemoSceneText();
	pr::ldraw::bytebuf CreateDemoSceneBinary();

	// Return the auto completion templates
	std::string AutoCompleteTemplates();
}