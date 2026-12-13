# small_gicp source archive

The build uses the unmodified upstream **v1.0.1** source archive bundled here.
Keep the archive and its `.sha256` file in source distributions; a clean build
does not need GitHub access. CMake checks the checksum before extraction.

- Upstream: https://github.com/koide3/small_gicp/tree/v1.0.1
- Archive: https://codeload.github.com/koide3/small_gicp/tar.gz/refs/tags/v1.0.1
- SHA256: `5aa0bc4f1a1d8c749f520315bbfbf57b6d4184d3c5452aa2567920876f65cb50`
- License: MIT; see `small_gicp.LICENSE` and `LICENSE` inside the archive.

To update this dependency, review the upstream version, replace the archive,
update the checksum and version paths in CMake/install.sh/tests, and run the
offline build tests. Do not replace this file with a Git LFS pointer or a Git
submodule: robots must receive the archive bytes with the project.

Eigen, OpenMP and the ROS/PCL dependencies must already be installed. No new
system package is introduced by bundling this existing dependency; the library
is built and installed with the workspace.
