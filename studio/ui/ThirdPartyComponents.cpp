#include "ThirdPartyComponents.h"
#include "PsThirdPartyConfig.h"
#include <QFile>
#include <QRegularExpression>
#include <QStringList>
#include <vtkVersion.h>
#ifdef HAVE_E57
#include <E57Version.h>
#endif
#ifdef HAVE_PDAL
#include <pdal/pdal_config.hpp>
#endif
#ifdef HAVE_ONNXRUNTIME
#include <onnxruntime_c_api.h>
#endif

namespace {

QString resource(const QString& path)
{
    QFile f(path);
    return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()) : QString();
}

QString orToVerify(const QString& v) { return v.isEmpty() ? kToVerify : v; }

ThirdPartyComponent component(const QString& name, const QString& version, const QString& license,
                              const QString& url, const QString& textName, const QString& note = {})
{
    return {name, orToVerify(version), license, url,
            resource(":/legal/third_party/" + textName + ".txt"), note, {}};
}

#ifdef HAVE_RUST_IMPORTER
// rust-crates.txt lists the crates of every platform (see
// studio/legal/generate_rust_crates.py); only this one's are returned.
std::vector<ThirdPartyComponent> rustCrates()
{
#if defined(Q_OS_WIN)
    const QString platform = "windows";
#elif defined(Q_OS_MACOS)
    const QString platform = "macos";
#else
    const QString platform = "linux";
#endif
    std::vector<ThirdPartyComponent> crates;
    bool keep = false;
    for (const QString& line : resource(":/legal/rust-crates.txt").split('\n')) {
        if (line.startsWith("@crate\t")) {
            const QStringList f = line.split('\t');
            keep = f.size() == 6 && f[5].split(',').contains(platform);
            if (keep) crates.push_back({f[1], f[2], f[3], f[4], {}, {}, {}});
        } else if (keep) {
            crates.back().text += line + '\n';
        }
    }
    return crates;
}
#endif

#ifdef OOC_HAVE_OPENMP
ThirdPartyComponent openMpRuntime()
{
    const QString runtime = PS_OPENMP_RUNTIME, version = PS_OPENMP_RUNTIME_VERSION;
    if (runtime == "gcc")
        return component("GCC OpenMP runtime (libgomp)", version,
                         "GPL-3.0-or-later WITH GCC-exception-3.1", "https://gcc.gnu.org",
                         "openmp-gcc", "The GPL v3 this exception refers to is shown by the "
                                       "License… button of the About window.");
    if (runtime == "llvm")
        return component("LLVM OpenMP runtime (libomp)", version, "Apache-2.0 WITH LLVM-exception",
                         "https://openmp.llvm.org", "openmp-llvm");
    // Shipped with Visual Studio, under Microsoft's own terms.
    return component("OpenMP runtime", version, kToVerify, {}, "openmp-" + runtime);
}
#endif

}  // namespace

std::vector<ThirdPartyComponent> thirdPartyComponents()
{
    std::vector<ThirdPartyComponent> list;

    const QString qt = qVersion();
    list.push_back(component("Qt (Core, Gui, Widgets, OpenGL, Concurrent)", qt, "LGPL-3.0-only",
        "https://www.qt.io", "qt",
        "PointSilva Studio uses the Qt library under the GNU Lesser General Public License "
        "version 3 (LGPL v3). Qt is Copyright (C) The Qt Company Ltd. and other contributors.\n"
        "The LGPL lets you change Qt and use your own version of it with this program. The "
        "source code of Qt " + qt + " is available from https://download.qt.io/official_releases/qt/ "
        "(older versions: https://download.qt.io/archive/qt/) and https://code.qt.io.\n"
        "The LGPL v3 adds permissions to the GPL v3, whose text is shown by the License… button "
        "of the About window."));

    list.push_back(component("VTK", vtkVersion::GetVTKVersion(), "BSD-3-Clause",
                             "https://vtk.org", "vtk"));

#ifdef HAVE_E57
    {
        // "E57Format-3.3.0-arm64-…" → "3.3.0"
        const QString id = QString::fromStdString(e57::Version::library());
        const auto m = QRegularExpression(R"(\d+(\.\d+)+)").match(id);
        list.push_back(component("libE57Format", m.captured(0), "BSL-1.0 AND BSD-3-Clause",
                                 "https://github.com/asmaloney/libE57Format", "libe57format"));
        list.push_back(component("Xerces-C++", PS_XERCES_VERSION, "Apache-2.0",
                                 "https://xerces.apache.org/xerces-c/", "xerces-c"));
    }
#endif
#ifdef HAVE_COPC
    list.push_back(component("laz-perf", PS_LAZPERF_VERSION, "Apache-2.0",
                             "https://github.com/hobu/laz-perf", "laz-perf"));
#endif
#ifdef HAVE_PDAL
    list.push_back(component("PDAL", QString::fromStdString(pdal::Config::versionString()),
                             "BSD-3-Clause", "https://pdal.io", "pdal"));
#endif
#ifdef OOC_HAVE_OPENMP
    list.push_back(openMpRuntime());
#endif
#ifdef HAVE_ONNXRUNTIME
    list.push_back(component("ONNX Runtime", OrtGetApiBase()->GetVersionString(), "MIT",
                             "https://onnxruntime.ai", "onnxruntime"));
#endif
#ifdef HAVE_RUST_IMPORTER
    {
        ThirdPartyComponent rust;
        rust.name     = "Rust crates";
        rust.children = rustCrates();
        rust.version  = rust.children.empty() ? kToVerify
                                              : QString("%1 crates").arg(rust.children.size());
        rust.license  = rust.children.empty() ? kToVerify : "see each crate";
        rust.url      = "https://crates.io";
        rust.note     = "Libraries linked into the Rust LAS / E57 importer. Expand this entry to "
                        "see them one by one.";
        list.push_back(std::move(rust));
    }
#endif

    // Fonts: versions from the "name" table of the files used.
    if (QFile::exists(":/branding/fonts/Inter-Regular.ttf"))
        list.push_back(component("Inter (font)", "4.1", "OFL-1.1", "https://rsms.me/inter/", "inter"));
    if (QFile::exists(":/branding/splash_studio@2x.png"))
        list.push_back(component("Space Grotesk (font)", "2.000", "OFL-1.1",
                                 "https://github.com/floriankarsten/space-grotesk", "space-grotesk",
                                 "Used to draw the PointSilva wordmark."));
    return list;
}
