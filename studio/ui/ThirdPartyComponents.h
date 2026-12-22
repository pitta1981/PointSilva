#pragma once
#include <QString>
#include <vector>

// ── Third-party components of this build ─────────────────────────────────────
//   Only what was compiled in. Versions come from the library itself where it
//   can tell, otherwise from the build system; licence texts are the files in
//   studio/legal, built in as :/legal. What cannot be established is reported
//   as kToVerify, never guessed.
struct ThirdPartyComponent {
    QString name;
    QString version;
    QString license;   // SPDX expression
    QString url;
    QString text;      // licence text; empty when it is not bundled
    QString note;      // shown above the text
    std::vector<ThirdPartyComponent> children;
};

inline const QString kToVerify = QStringLiteral("[DA VERIFICARE]");

std::vector<ThirdPartyComponent> thirdPartyComponents();
