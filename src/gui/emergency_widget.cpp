// emergency_widget.cpp - emergency vehicle preemption (group feature)
#include "pages.h"

#include <QButtonGroup>
#include <QCheckBox>
#include <QTableWidget>

EmergencyPage::EmergencyPage(Application &a, Controls &c) : Page(a, c)
{
    auto *h = new QHBoxLayout(this);
    h->setContentsMargins(16, 16, 16, 16);
    h->setSpacing(12);
    auto *left = new QVBoxLayout;
    auto *req = new Card("Request priority");
    req->body->addWidget(dimLabel("Where does the emergency vehicle come from?"));
    auto *row = new QHBoxLayout;
    auto *group = new QButtonGroup(this);
    for (const char *r : {"N", "S", "E", "W", "C"}) {
        auto *b = button(QString(r) == "C" ? "Corridor route" : routeName(r));
        b->setCheckable(true);
        b->setChecked(QString(r) == "N");
        group->addButton(b);
        row->addWidget(b);
        routes_ << b;
        connect(b, &QPushButton::clicked, this, [this, r] { route_ = r; });
    }
    req->body->addLayout(row);
    priority_ = new QCheckBox("Preemption on (turn off to see the vehicle wait like everybody else)");
    priority_->setChecked(true);
    req->body->addWidget(priority_);
    auto *row2 = new QHBoxLayout;
    go_ = button("EMERGENCY", "danger");
    go_->setMinimumHeight(46);
    cancel_ = button("Cancel preemption");
    cancel_->setMinimumHeight(46);
    row2->addWidget(go_, 2);
    row2->addWidget(cancel_, 1);
    req->body->addLayout(row2);
    left->addWidget(req);

    auto *st = new Card("Status");
    status_ = new QLabel("Normal operation");
    status_->setObjectName("tileValue");
    details_ = new QLabel;
    details_->setWordWrap(true);
    st->body->addWidget(status_);
    st->body->addWidget(details_);
    left->addWidget(st);
    auto *seq = new Card("Sequence");
    steps_ = new QLabel;
    steps_->setTextFormat(Qt::RichText);
    seq->body->addWidget(steps_);
    left->addWidget(seq);
    left->addStretch(1);
    h->addLayout(left, 1);

    auto *hist = new Card("Emergency history");
    history_ = makeTable({"Requested at", "Route", "Preemption", "Duration", "Result"});
    hist->body->addWidget(history_);
    h->addWidget(hist, 1);

    connect(go_, &QPushButton::clicked, this, [this] {
        if (!app_.emergency(route_.toStdString(), priority_->isChecked()))
            ctl_.message("The request was not delivered. Is the simulation running?");
    });
    connect(cancel_, &QPushButton::clicked, this, [this] { app_.cancelEmergency(); });
}

void EmergencyPage::refresh(const Snapshot &s)
{
    const bool run = app_.running(), pre = s.num("intersection", "preempt") > 0, cor = s.num("corridor", "emg") > 0;
    go_->setEnabled(run);
    cancel_->setEnabled(run && (pre || cor));
    const QString ph = s.str("intersection", "phase");
    const double pos = s.num("corridor", "emgpos", -1);
    const bool hold = ph.startsWith("EMG");
    const QString lane = s.str("intersection", "preemptlane", "-");
    status_->setText(pre ? (hold ? "Priority green for " : "Clearing the junction for ") + routeName(lane)
                     : cor ? "Vehicle drives through the corridor" : "Normal operation");
    const int n = (int)s.num("corridor", "n", 4);
    QString d;
    if (pre || cor) {
        QStringList aff = {"1"};
        for (int j = 2; cor && j <= n; j++)
            if (pos < (j - 1) * s.num("corridor", "spacing", 300)) aff << QString::number(j);
        if (cor && !pre) aff.removeFirst();
        d = QString("Affected junctions: %1\n").arg(aff.join(", "));
        QString where = "on the approach";
        auto inc = s.list("intersection", "incoming");
        if (cor && !pre && pos >= 0) where = QString("%1 m after junction 1").arg(pos, 0, 'f', 0);
        else if (inc.isEmpty()) where = "at the stop line or crossing";
        else where = QString("on the approach, %1 % of the way").arg(100 * inc[0].section(':', 2).toDouble(), 0, 'f', 0);
        d += "Vehicle position: " + where + "\n";
        d += QString("Preemption active for %1 s\nNormal phase timer (SIGALRM): %2")
                 .arg(std::max(s.num("intersection", "preemptfor"), s.num("corridor", "emgfor")), 0, 'f', 0)
                 .arg(pre ? "blocked by sigprocmask()" : "running again");
    } else {
        d = run ? "The normal signal cycle is running in all modules." : "The simulation is stopped.";
    }
    details_->setText(d);
    int step = !pre && !cor ? 0 : pre && !hold ? 1 : pre ? 2 : 3;
    const char *names[] = {"Normal signal cycle", "Yellow, all-red and pedestrian clearance", "Emergency green, held until the vehicle has passed",
                           "Corridor junctions are released one after another, then resynchronised"};
    QString html;
    for (int i = 0; i < 4; i++)
        html += QString("<p style='margin:4px'>%1 %2%3%4</p>").arg(i == step ? "▶" : "•", i == step ? "<b>" : "<span style='color:#9fb0ca'>",
                                                                  names[i], i == step ? "</b>" : "</span>");
    if (steps_->text() != html) steps_->setText(html);
    auto h = app_.emergencyHistory();
    for (size_t i = 0; i < h.size(); i++) {
        auto &r = h[h.size() - 1 - i];                 // newest first
        setTable(history_, i, 0, QString("%1 s").arg(r.requested, 0, 'f', 0));
        setTable(history_, i, 1, routeName(QString::fromStdString(r.route)));
        setTable(history_, i, 2, r.priority ? "on" : "off");
        setTable(history_, i, 3, r.duration < 0 ? "…" : QString("%1 s").arg(r.duration, 0, 'f', 1));
        setTable(history_, i, 4, QString::fromStdString(r.status));
    }
}
