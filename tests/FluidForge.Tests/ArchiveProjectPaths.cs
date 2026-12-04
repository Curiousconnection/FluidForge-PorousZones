using System;
using System.IO;
using System.Linq;
using FluidForge.Core;

namespace FluidForge.Tests
{
    /// <summary>
    /// Test-only helper for locating archived benchmark and legacy project folders
    /// under <c>docs/archive/</c> and <c>docs/archive/benchmarks/</c>.
    /// </summary>
    internal static class ArchiveProjectPaths
    {
        private static readonly Lazy<ProjectRegistry> ArchivedRegistry = new(() =>
            ProjectRegistry.FromTypes(
                typeof(ArchiveProjectPaths).Assembly
                    .GetTypes()
                    .Where(t => t.Namespace != null
                        && t.Namespace.StartsWith("FluidForge.Projects.", StringComparison.Ordinal))));

        public static IProjectDefinition ResolveArchivedDefinition(string projectName)
            => ArchivedRegistry.Value.Resolve(projectName);

        public static string ResolveRepositoryRoot()
        {
            return ProjectPaths.ResolveRepositoryRoot()
                ?? throw new DirectoryNotFoundException("Could not locate FluidForge repository root.");
        }

        public static string ResolveArchiveRoot()
        {
            return Path.Combine(ResolveRepositoryRoot(), "docs", "archive");
        }

        public static string ResolveBenchmarksRoot()
        {
            return Path.Combine(ResolveArchiveRoot(), "benchmarks");
        }

        public static string ResolveBenchmarkDirectory(string projectName)
        {
            string dir = Path.Combine(ResolveBenchmarksRoot(), projectName);
            if (!Directory.Exists(dir))
                throw new DirectoryNotFoundException($"Archived benchmark project directory not found: {dir}");
            return dir;
        }

        public static string ResolveLegacyDirectory(string projectName)
        {
            string dir = Path.Combine(ResolveArchiveRoot(), projectName);
            if (!Directory.Exists(dir))
                throw new DirectoryNotFoundException($"Archived legacy project directory not found: {dir}");
            return dir;
        }

        public static string ResolveArchivedProjectDirectory(string projectName)
        {
            string benchmarkDir = Path.Combine(ResolveBenchmarksRoot(), projectName);
            if (Directory.Exists(benchmarkDir))
                return benchmarkDir;

            string legacyDir = Path.Combine(ResolveArchiveRoot(), projectName);
            if (Directory.Exists(legacyDir))
                return legacyDir;

            throw new DirectoryNotFoundException(
                $"Archived project '{projectName}' not found under '{ResolveBenchmarksRoot()}' or '{ResolveArchiveRoot()}'.");
        }
    }
}
