#if NETFRAMEWORK
namespace System.Runtime.CompilerServices;

/// <summary>Compiler marker for init-only record properties on .NET Framework.</summary>
internal static class IsExternalInit
{}
#endif
