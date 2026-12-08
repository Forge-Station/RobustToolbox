using System;
using System.IO;
using Microsoft.IO;
using Robust.Shared.Log;
using Robust.Shared.Utility;

namespace Robust.Shared.GameObjects;

/// <summary>
/// Generic memory manager for engine use.
/// </summary>
internal sealed class RobustMemoryManager
{
    // Let's be real this is a bandaid for pooling bullshit at an engine level and I don't know what
    // good memory management looks like for PVS or the RobustSerializer.

    private static readonly RecyclableMemoryStreamManager MemStreamManager = new(new RecyclableMemoryStreamManager.Options
    {
        ThrowExceptionOnToArray = true,
    });

    public RobustMemoryManager()
    {
        // Forge-Change-Start: these events can be raised on the GC finalizer thread, where an exception
        // always kills the whole process. Log them instead.
        MemStreamManager.StreamDoubleDisposed += (sender, args) =>
            Logger.GetSawmill("mem").Error(
                $"Found double disposed stream {args.Id} ({args.Tag}).\nAllocated at: {args.AllocationStack ?? "<enable net.memstream_callstacks>"}\nFirst dispose: {args.DisposeStack1}\nSecond dispose: {args.DisposeStack2}");

        MemStreamManager.StreamFinalized += (sender, args) =>
            Logger.GetSawmill("mem").Error(
                $"Stream {args.Id} ({args.Tag}) finalized but not disposed indicating a leak.\nAllocated at: {args.AllocationStack ?? "<enable net.memstream_callstacks>"}");
        // Forge-Change-End

        MemStreamManager.StreamOverCapacity += (sender, args) =>
            throw new InvalidOperationException("Stream over memory capacity");
    }

    /// <summary>
    /// Forge-Change: whether to record allocation call stacks for pooled streams, to find leaks. Expensive.
    /// </summary>
    public static void SetGenerateCallStacks(bool value)
    {
        MemStreamManager.Settings.GenerateCallStacks = value;
    }

    public static MemoryStream GetMemoryStream()
    {
        var stream = MemStreamManager.GetStream("RobustMemoryManager");
        DebugTools.Assert(stream.Position == 0);
        return stream;
    }

    public static MemoryStream GetMemoryStream(int length)
    {
        var stream = MemStreamManager.GetStream("RobustMemoryManager", length);
        DebugTools.Assert(stream.Position == 0);
        return stream;
    }
}
