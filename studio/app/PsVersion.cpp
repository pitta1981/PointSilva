#include "PsVersion.h"
#include <QStringList>

namespace psver {

static const QString kSep = QStringLiteral(" · ");

static QString versionPart() { return "Version " + version(); }
static QString buildPart()   { return buildNumber().isEmpty() ? QString() : "build " + buildNumber(); }
static QString hashPart()    { return gitHash().isEmpty() ? QString() : gitHash() + (gitDirty() ? "*" : ""); }

static QString joined(QStringList parts)
{
    parts.removeAll(QString());
    return parts.join(kSep);
}

QString shortString()
{
    return joined({versionPart(), buildNumber().isEmpty() ? hashPart() : buildPart()});
}

QString fullString()
{
    return joined({versionPart(), buildPart(), hashPart(), buildDate()});
}

QString copyrightLine() { return QStringLiteral("© 2026 S. Pittaluga, D. Cabiddu (IMATI-GE / CNR)"); }
QString licenseLine()   { return QStringLiteral("Dual license: GPL v3 or later, or commercial"); }

}  // namespace psver
