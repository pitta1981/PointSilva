#include "LegalDialogs.h"
#include "ThirdPartyComponents.h"
#include <QDesktopServices>
#include <QDialogButtonBox>
#include <QFile>
#include <QFontDatabase>
#include <QHeaderView>
#include <QPushButton>
#include <QRegularExpression>
#include <QSplitter>
#include <QTextBrowser>
#include <QTextCursor>
#include <QTreeWidget>
#include <QUrl>
#include <QVBoxLayout>

namespace {

QString readText(const QString& path)
{
    QFile f(path);
    return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()) : QString();
}

// Licence texts are laid out in columns: fixed-width font, line breaks kept.
QString preformatted(const QString& text)
{
    return QString("<pre style=\"font-family:'%1'; white-space:pre-wrap;\">%2</pre>")
        .arg(QFontDatabase::systemFont(QFontDatabase::FixedFont).family(), text.toHtmlEscaped());
}

// Escaped paragraphs with the web addresses made clickable.
QString noteHtml(const QString& note)
{
    static const QRegularExpression url(R"((https://[^\s)]*[^\s).,]))");
    QString html = note.toHtmlEscaped();
    html.replace(url, R"(<a href="\1">\1</a>)");
    return "<p>" + html.replace("\n", "</p><p>") + "</p>";
}

QDialogButtonBox* closeButton(QDialog* dlg)
{
    auto* box = new QDialogButtonBox(QDialogButtonBox::Close);
    box->button(QDialogButtonBox::Close)->setDefault(true);
    QObject::connect(box, &QDialogButtonBox::rejected, dlg, &QDialog::reject);
    return box;
}

}  // namespace

// ── LicenseDialog ────────────────────────────────────────────────────────────
LicenseDialog::LicenseDialog(QWidget* parent) : QDialog(parent)
{
    setWindowTitle("PointSilva license");
    resize(760, 640);

    auto* view = new QTextBrowser;
    view->setOpenExternalLinks(true);
    view->setMarkdown(readText(":/legal/LICENSING.md"));
    QTextCursor end(view->document());
    end.movePosition(QTextCursor::End);
    end.insertBlock(QTextBlockFormat(), QTextCharFormat());
    end.insertHtml(preformatted(readText(":/legal/LICENSE")));

    auto* buttons = closeButton(this);
    auto* online  = buttons->addButton("View online", QDialogButtonBox::ActionRole);
    online->setAutoDefault(false);
    connect(online, &QPushButton::clicked, this, [] {
        QDesktopServices::openUrl(QUrl("https://www.gnu.org/licenses/gpl-3.0.html"));
    });

    auto* layout = new QVBoxLayout(this);
    layout->addWidget(view);
    layout->addWidget(buttons);
}

// ── ThirdPartyDialog ─────────────────────────────────────────────────────────
ThirdPartyDialog::ThirdPartyDialog(QWidget* parent) : QDialog(parent)
{
    setWindowTitle("Third-party components");
    resize(1080, 700);

    auto* tree = new QTreeWidget;
    tree->setHeaderLabels({"Component", "Version", "License", "Website"});
    tree->setAlternatingRowColors(true);
    tree->setUniformRowHeights(true);

    // The text goes with its row; the component list itself is not kept.
    constexpr int kHtmlRole = Qt::UserRole;
    auto addRow = [&](auto& self, const ThirdPartyComponent& c, QTreeWidgetItem* under) -> void {
        auto* row = new QTreeWidgetItem({c.name, c.version, c.license, c.url});
        QString html = "<h3>" + c.name.toHtmlEscaped() + "</h3>";
        const QString link = c.url.toHtmlEscaped();
        html += QString("<p>Version: %1<br>License: %2<br>Website: <a href=\"%3\">%3</a></p>")
                    .arg(c.version.toHtmlEscaped(), c.license.toHtmlEscaped(), link);
        if (!c.note.isEmpty()) html += noteHtml(c.note);
        if (!c.text.isEmpty())        html += preformatted(c.text);
        else if (c.children.empty())  html += "<p><i>license text not bundled</i></p>";
        row->setData(0, kHtmlRole, html);
        row->setToolTip(2, c.license);
        if (under) under->addChild(row); else tree->addTopLevelItem(row);
        for (const ThirdPartyComponent& child : c.children) self(self, child, row);
    };
    for (const ThirdPartyComponent& c : thirdPartyComponents()) addRow(addRow, c, nullptr);

    // Sized on the top-level rows: one crate has a very long licence expression,
    // which would push the website out of view (tooltip and text show it whole).
    tree->header()->setStretchLastSection(false);
    for (int col = 0; col < 4; ++col) tree->resizeColumnToContents(col);
    tree->header()->setStretchLastSection(true);

    auto* text = new QTextBrowser;
    text->setOpenExternalLinks(true);
    connect(tree, &QTreeWidget::currentItemChanged, text, [text](QTreeWidgetItem* row) {
        if (row) text->setHtml(row->data(0, kHtmlRole).toString());
    });

    auto* split = new QSplitter(Qt::Vertical);
    split->addWidget(tree);
    split->addWidget(text);
    split->setChildrenCollapsible(false);
    split->setSizes({300, 340});

    auto* layout = new QVBoxLayout(this);
    layout->addWidget(split);
    layout->addWidget(closeButton(this));
    tree->setCurrentItem(tree->topLevelItem(0));
}
