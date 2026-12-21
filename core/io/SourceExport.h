#pragma once
#include "OocCloud.h"
#include <QString>
#include <QStringList>
#include <array>
#include <functional>
#include <map>
#include <vector>

class PointMask;

// ─────────────────────────────────────────────────────────────────────────────
//  SourceExport — chosen sources of a cloud to LAS or E57, aligned or not
// ─────────────────────────────────────────────────────────────────────────────
//
//   A cloud built by import, merge and append is made of sources: the files
//   that went into it, some of them aligned to it with a rigid transformation
//   (their registration, kept in the source list). This exports any choice of
//   them:
//
//   • one file per source, or all of them in one file;
//   • to LAS (or LAZ) or E57, whatever format each came from;
//   • in the cloud's coordinates (aligned — what is stored), or in the
//     coordinates each had before it was aligned (the inverse of its
//     registration applied, and the coordinate system it declared then).
//
//   A source written back to its own format goes through CloudWriter and
//   keeps everything: a LAS source every record byte (only X/Y/Z
//   requantised when it is moved) and its header and VLRs; an E57 source its
//   scans, poses (moved), images and stored fields. A conversion carries the
//   fields the two formats share — coordinates, intensity, colour, returns,
//   time — and says which it drops. Several sources in one LAS file become
//   LAS 1.4 point format 6 (7 with colour) with a scale chosen for the
//   extent; in one E57 file each E57 source contributes its scans and each
//   LAS source one scan.
//
//   Each source has its own coordinates: an aligned one is exported as the
//   cloud stores it (transformed) or moved back to where its file had it.
//
//   What was added to the cloud after import — points hidden, points labelled
//   by hand or by the AI classifier (the point mask) — is optional too:
//   hidden points can be left out, and each chosen label is written as a LAS
//   classification code, the other points keeping the class they came with.
//   Classes go to LAS/LAZ only (E57 has no classification field); a legend
//   of the codes is written next to the file.
//
//   Next to every file written from an aligned source goes, if asked, its
//   registration matrix as text (4 rows of 4 numbers, original → cloud
//   coordinates): the matrix that moves the exported data onto the cloud
//   when it is exported in its original coordinates, and the record of what
//   was applied when it is exported aligned.

struct SourceRegistration {
    bool    aligned = false;
    double  matrix[16] = {1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1};   // original → cloud
    QString originalWkt;     // the coordinate system declared before alignment ("" = none/unknown)
    bool    originalWktKnown = false;
    QString at;              // when it was aligned (ISO 8601)
};

struct SourceExportJob {
    enum class Format { Las, Laz, E57 };
    enum class Frame  { Aligned, Original };

    std::vector<int> sources;            // source ids; {-1} for an ordinary (single-source) file
    Format  format   = Format::Las;
    Frame   frame    = Frame::Aligned;          // for the sources not in frameOf
    std::map<int, Frame> frameOf;               // per source: transformed or original coordinates
    Frame frameFor(int id) const {
        const auto it = frameOf.find(id);
        return it == frameOf.end() ? frame : it->second;
    }
    bool    combined = false;            // one file for all; otherwise one per source
    QString outPath;                     // combined: the file; otherwise the folder…
    bool    outIsFile = false;           // …or, with one source, its file
    bool    writeMatrix   = true;        // the registration of aligned sources, as .txt
    bool    preserveOrder = true;        // where the stored source index allows it
    // What the point mask adds (null mask: nothing of it is used).
    const PointMask* mask = nullptr;
    bool includeHidden = true;           // points hidden in the viewer
    std::map<int, int> classOf;          // label id → LAS classification code to write
    std::function<void(int)> progress;   // 0..100
};

// What the mask holds, per source: points hidden and points per label.
struct MaskCounts {
    struct Per { uint64_t hidden = 0; std::array<uint64_t, 64> label{}; };
    std::map<int, Per> bySource;
};

class SourceExport
{
public:
    // The sources a cloud is made of: their ids ({-1} for an ordinary file).
    static std::vector<int> sourceIds(const OocCloud& cloud);
    static QString sourceName(const OocCloud& cloud, int id);
    static QString sourceFormatName(const OocCloud& cloud, int id);   // "LAS", "E57", "—"
    static uint64_t sourcePoints(const OocCloud& cloud, int id);

    // A source's alignment, as the source list records it.
    static SourceRegistration registration(const OocCloud& cloud, int id);

    // LAS point format of a LAS source (-1 for any other).
    static int lasFormat(const OocCloud& cloud, int id);

    // Hidden and labelled points of the mask in each source (reads the
    // attribute blocks of the nodes that have flags, no others).
    static MaskCounts maskCounts(const OocCloud& cloud, const PointMask& mask,
                                 const std::vector<int>& ids);

    // The LAS class code a label name suggests (ASPRS names: ground 2, building 6…),
    // or -1 when it names none of them.
    static int suggestedClass(const QString& labelName);

    // Whether the source has per-point records to export at all.
    static bool exportable(const OocCloud& cloud, int id);

    // One line: what of the source this format keeps and what it drops.
    static QString describe(const OocCloud& cloud, int id, SourceExportJob::Format format,
                            bool combined);

    // The file name a per-source export gives it (without folder).
    static QString fileName(const OocCloud& cloud, int id, const SourceExportJob& job);

    // Runs the export. `written` gets every file created (data and matrices).
    static bool run(const OocCloud& cloud, const SourceExportJob& job,
                    QStringList* written, QString* error);
};
