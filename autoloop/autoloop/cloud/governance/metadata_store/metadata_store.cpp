/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file metadata_store.cpp
 * @brief Persistent episode metadata index: PostgreSQL (libpq), SQLite3 WAL, or atomic JSONL.
 */

#include "cloud/governance/metadata_store/metadata_store.hpp"

#include <cstdlib>
#include <filesystem>
#include <sstream>

#ifdef AUTOLOOP_WITH_SQLITE3
#include <sqlite3.h>
#endif

#ifdef AUTOLOOP_WITH_LIBPQ
#include <libpq-fe.h>
#endif

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool IsSqlitePath(const std::string& path) {
    auto EndsWith = [&](const std::string& suf) {
        return path.size() >= suf.size() &&
               path.compare(path.size() - suf.size(), suf.size(), suf) == 0;
    };
    return EndsWith(".db") || EndsWith(".sqlite") || EndsWith(".sqlite3");
}

bool IsPostgresDsn(const std::string& path) {
    return path.rfind("postgres://", 0) == 0 ||
           path.rfind("postgresql://", 0) == 0;
}

#ifdef AUTOLOOP_WITH_SQLITE3
std::string ColText(sqlite3_stmt* stmt, int col) {
    const unsigned char* txt = sqlite3_column_text(stmt, col);
    return txt != nullptr ? reinterpret_cast<const char*>(txt) : "";
}

EpisodeMetaRecord RowToRecord(sqlite3_stmt* stmt) {
    EpisodeMetaRecord r;
    r.episode_id = ColText(stmt, 0);
    r.robot_id = ColText(stmt, 1);
    r.policy_version = ColText(stmt, 2);
    r.env_version = ColText(stmt, 3);
    r.git_sha = ColText(stmt, 4);
    r.seed = ColText(stmt, 5);
    r.content_sha256 = ColText(stmt, 6);
    r.priority = sqlite3_column_int(stmt, 7);
    r.admitted = sqlite3_column_int(stmt, 8) != 0;
    return r;
}
#endif

#ifdef AUTOLOOP_WITH_LIBPQ
EpisodeMetaRecord PgRowToRecord(PGresult* res, int row) {
    EpisodeMetaRecord r;
    r.episode_id = PQgetvalue(res, row, 0);
    r.robot_id = PQgetvalue(res, row, 1);
    r.policy_version = PQgetvalue(res, row, 2);
    r.env_version = PQgetvalue(res, row, 3);
    r.git_sha = PQgetvalue(res, row, 4);
    r.seed = PQgetvalue(res, row, 5);
    r.content_sha256 = PQgetvalue(res, row, 6);
    r.priority = std::atoi(PQgetvalue(res, row, 7));
    const char* adm = PQgetvalue(res, row, 8);
    r.admitted = (adm != nullptr && (adm[0] == 't' || adm[0] == '1'));
    return r;
}
#endif

}  // namespace

bool MetadataStore::PostgresAvailable() {
#ifdef AUTOLOOP_WITH_LIBPQ
    return true;
#else
    return false;
#endif
}

MetadataStore::~MetadataStore() {
    std::lock_guard<std::mutex> lock(mu_);
    CloseDbLocked();
}

void MetadataStore::CloseDbLocked() {
#ifdef AUTOLOOP_WITH_SQLITE3
    if (db_ != nullptr) {
        sqlite3_close(static_cast<sqlite3*>(db_));
        db_ = nullptr;
    }
#else
    db_ = nullptr;
#endif
#ifdef AUTOLOOP_WITH_LIBPQ
    if (pg_ != nullptr) {
        PQfinish(static_cast<PGconn*>(pg_));
        pg_ = nullptr;
    }
#else
    pg_ = nullptr;
#endif
}

common::Status MetadataStore::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    CloseDbLocked();
    ok_ = true;
    return common::Status::OK();
}

common::Status MetadataStore::Init(const std::string& store_path) {
    std::lock_guard<std::mutex> lock(mu_);
    CloseDbLocked();
    store_path_ = store_path;
    records_.clear();

    if (!store_path_.empty() && IsPostgresDsn(store_path_)) {
#ifdef AUTOLOOP_WITH_LIBPQ
        PGconn* conn = PQconnectdb(store_path_.c_str());
        if (conn == nullptr || PQstatus(conn) != CONNECTION_OK) {
            std::string err =
                conn ? PQerrorMessage(conn) : "PQconnectdb null";
            if (conn) PQfinish(conn);
            return common::Status::Error("postgres connect failed: " + err);
        }
        const char* kPgSchema =
            "CREATE TABLE IF NOT EXISTS episodes ("
            "  episode_id TEXT PRIMARY KEY,"
            "  robot_id TEXT NOT NULL,"
            "  policy_version TEXT NOT NULL,"
            "  env_version TEXT NOT NULL,"
            "  git_sha TEXT NOT NULL,"
            "  seed TEXT NOT NULL,"
            "  content_sha256 TEXT NOT NULL,"
            "  priority INTEGER NOT NULL,"
            "  admitted BOOLEAN NOT NULL"
            ");"
            "CREATE INDEX IF NOT EXISTS idx_ep_admitted ON episodes(admitted);"
            "CREATE INDEX IF NOT EXISTS idx_ep_policy ON episodes(policy_version);"
            "CREATE INDEX IF NOT EXISTS idx_ep_sha ON episodes(content_sha256);";
        PGresult* res = PQexec(conn, kPgSchema);
        if (PQresultStatus(res) != PGRES_COMMAND_OK) {
            std::string err = PQerrorMessage(conn);
            PQclear(res);
            PQfinish(conn);
            return common::Status::Error("postgres schema failed: " + err);
        }
        PQclear(res);
        pg_ = conn;
        ok_ = true;
        return common::Status::OK();
#else
        return common::Status::Error("built without libpq");
#endif
    }

#ifdef AUTOLOOP_WITH_SQLITE3
    if (!store_path_.empty() && IsSqlitePath(store_path_)) {
        const std::string dir = common::DirName(store_path_);
        if (!dir.empty() && !common::EnsureDirectory(dir)) {
            return common::Status::Error("mkdir sqlite dir");
        }
        sqlite3* raw_db = nullptr;
        if (sqlite3_open(store_path_.c_str(), &raw_db) != SQLITE_OK) {
            if (raw_db != nullptr) {
                sqlite3_close(raw_db);
            }
            return common::Status::Error("sqlite3_open failed");
        }
        const char* kSchemaSql =
            "PRAGMA journal_mode=WAL;"
            "PRAGMA synchronous=NORMAL;"
            "CREATE TABLE IF NOT EXISTS episodes ("
            "  episode_id TEXT PRIMARY KEY,"
            "  robot_id TEXT NOT NULL,"
            "  policy_version TEXT NOT NULL,"
            "  env_version TEXT NOT NULL,"
            "  git_sha TEXT NOT NULL,"
            "  seed TEXT NOT NULL,"
            "  content_sha256 TEXT NOT NULL,"
            "  priority INTEGER NOT NULL,"
            "  admitted INTEGER NOT NULL"
            ");"
            "CREATE INDEX IF NOT EXISTS idx_ep_admitted ON episodes(admitted);"
            "CREATE INDEX IF NOT EXISTS idx_ep_policy ON episodes(policy_version);"
            "CREATE INDEX IF NOT EXISTS idx_ep_sha ON episodes(content_sha256);";
        char* err = nullptr;
        if (sqlite3_exec(raw_db, kSchemaSql, nullptr, nullptr, &err) !=
            SQLITE_OK) {
            std::string msg = err != nullptr ? err : "sqlite schema error";
            sqlite3_free(err);
            sqlite3_close(raw_db);
            return common::Status::Error(msg);
        }
        db_ = raw_db;
        ok_ = true;
        return common::Status::OK();
    }
#endif

    if (!store_path_.empty() && common::PathExists(store_path_)) {
        std::string content;
        if (!common::ReadFile(store_path_, &content)) {
            return common::Status::Error("read metadata store");
        }
        std::istringstream in(content);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) {
                continue;
            }
            EpisodeMetaRecord r;
            std::string prio;
            std::string adm;
            if (!common::JsonGetString(line, "episode_id", &r.episode_id) ||
                r.episode_id.empty()) {
                continue;
            }
            common::JsonGetString(line, "robot_id", &r.robot_id);
            common::JsonGetString(line, "policy_version", &r.policy_version);
            common::JsonGetString(line, "env_version", &r.env_version);
            common::JsonGetString(line, "git_sha", &r.git_sha);
            common::JsonGetString(line, "seed", &r.seed);
            common::JsonGetString(line, "content_sha256", &r.content_sha256);
            if (common::JsonGetString(line, "priority", &prio) &&
                !prio.empty()) {
                try {
                    r.priority = std::stoi(prio);
                } catch (...) {
                    r.priority = 0;
                }
            }
            if (common::JsonGetString(line, "admitted", &adm)) {
                r.admitted = (adm == "true" || adm == "1");
            }
            records_[r.episode_id] = std::move(r);
        }
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status MetadataStore::Put(const common::EpisodeSidecar& sidecar) {
    EpisodeMetaRecord r;
    r.episode_id = sidecar.episode_id();
    r.robot_id = sidecar.robot_id();
    r.policy_version = sidecar.version().policy_version();
    r.env_version = sidecar.version().env_version();
    r.git_sha = sidecar.version().git_sha();
    r.seed = sidecar.version().seed();
    r.content_sha256 = sidecar.content_sha256();
    r.priority = sidecar.priority();
    r.admitted = sidecar.admitted();
    return PutRecord(r);
}

common::Status MetadataStore::PutRecord(const EpisodeMetaRecord& record) {
    if (record.episode_id.empty()) {
        return common::Status::Error("empty episode_id");
    }
    std::lock_guard<std::mutex> lock(mu_);
#ifdef AUTOLOOP_WITH_LIBPQ
    if (pg_ != nullptr) {
        const char* kSql =
            "INSERT INTO episodes(episode_id, robot_id, policy_version, "
            "env_version, git_sha, seed, content_sha256, priority, admitted) "
            "VALUES($1,$2,$3,$4,$5,$6,$7,$8,$9) "
            "ON CONFLICT(episode_id) DO UPDATE SET "
            "robot_id=EXCLUDED.robot_id, policy_version=EXCLUDED.policy_version, "
            "env_version=EXCLUDED.env_version, git_sha=EXCLUDED.git_sha, "
            "seed=EXCLUDED.seed, content_sha256=EXCLUDED.content_sha256, "
            "priority=EXCLUDED.priority, admitted=EXCLUDED.admitted;";
        const std::string prio = std::to_string(record.priority);
        const char* adm = record.admitted ? "true" : "false";
        const char* params[9] = {record.episode_id.c_str(),
                                 record.robot_id.c_str(),
                                 record.policy_version.c_str(),
                                 record.env_version.c_str(),
                                 record.git_sha.c_str(),
                                 record.seed.c_str(),
                                 record.content_sha256.c_str(),
                                 prio.c_str(),
                                 adm};
        PGresult* res = PQexecParams(static_cast<PGconn*>(pg_), kSql, 9,
                                     nullptr, params, nullptr, nullptr, 0);
        const bool ok_step = (PQresultStatus(res) == PGRES_COMMAND_OK);
        PQclear(res);
        if (!ok_step) {
            return common::Status::Error("postgres put failed");
        }
        ok_ = true;
        return common::Status::OK();
    }
#endif
#ifdef AUTOLOOP_WITH_SQLITE3
    if (db_ != nullptr) {
        const char* kSql =
            "INSERT OR REPLACE INTO episodes("
            "episode_id, robot_id, policy_version, env_version, git_sha, seed, "
            "content_sha256, priority, admitted) VALUES(?,?,?,?,?,?,?,?,?);";
        sqlite3_stmt* stmt = nullptr;
        if (sqlite3_prepare_v2(static_cast<sqlite3*>(db_), kSql, -1, &stmt,
                               nullptr) != SQLITE_OK) {
            return common::Status::Error("sqlite prepare put");
        }
        sqlite3_bind_text(stmt, 1, record.episode_id.c_str(), -1,
                          SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 2, record.robot_id.c_str(), -1,
                          SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 3, record.policy_version.c_str(), -1,
                          SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 4, record.env_version.c_str(), -1,
                          SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 5, record.git_sha.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 6, record.seed.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 7, record.content_sha256.c_str(), -1,
                          SQLITE_TRANSIENT);
        sqlite3_bind_int(stmt, 8, record.priority);
        sqlite3_bind_int(stmt, 9, record.admitted ? 1 : 0);
        const int rc = sqlite3_step(stmt);
        sqlite3_finalize(stmt);
        if (rc != SQLITE_DONE) {
            return common::Status::Error("sqlite step put");
        }
        ok_ = true;
        return common::Status::OK();
    }
#endif
    records_[record.episode_id] = record;
    ok_ = true;
    return common::Status::OK();
}

std::optional<EpisodeMetaRecord> MetadataStore::Get(
    const std::string& episode_id) const {
    std::lock_guard<std::mutex> lock(mu_);
#ifdef AUTOLOOP_WITH_LIBPQ
    if (pg_ != nullptr) {
        const char* kSql =
            "SELECT episode_id, robot_id, policy_version, env_version, "
            "git_sha, seed, content_sha256, priority, admitted "
            "FROM episodes WHERE episode_id = $1;";
        const char* params[1] = {episode_id.c_str()};
        PGresult* res = PQexecParams(static_cast<PGconn*>(pg_), kSql, 1,
                                     nullptr, params, nullptr, nullptr, 0);
        std::optional<EpisodeMetaRecord> out;
        if (PQresultStatus(res) == PGRES_TUPLES_OK && PQntuples(res) > 0) {
            out = PgRowToRecord(res, 0);
        }
        PQclear(res);
        return out;
    }
#endif
#ifdef AUTOLOOP_WITH_SQLITE3
    if (db_ != nullptr) {
        const char* kSql =
            "SELECT episode_id, robot_id, policy_version, env_version, "
            "git_sha, seed, content_sha256, priority, admitted "
            "FROM episodes WHERE episode_id = ?;";
        sqlite3_stmt* stmt = nullptr;
        if (sqlite3_prepare_v2(static_cast<sqlite3*>(db_), kSql, -1, &stmt,
                               nullptr) != SQLITE_OK) {
            return std::nullopt;
        }
        sqlite3_bind_text(stmt, 1, episode_id.c_str(), -1, SQLITE_TRANSIENT);
        std::optional<EpisodeMetaRecord> res;
        if (sqlite3_step(stmt) == SQLITE_ROW) {
            res = RowToRecord(stmt);
        }
        sqlite3_finalize(stmt);
        return res;
    }
#endif
    auto it = records_.find(episode_id);
    if (it == records_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::vector<EpisodeMetaRecord> MetadataStore::QueryAdmitted() const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<EpisodeMetaRecord> out;
#ifdef AUTOLOOP_WITH_LIBPQ
    if (pg_ != nullptr) {
        const char* kSql =
            "SELECT episode_id, robot_id, policy_version, env_version, "
            "git_sha, seed, content_sha256, priority, admitted "
            "FROM episodes WHERE admitted = TRUE;";
        PGresult* res = PQexec(static_cast<PGconn*>(pg_), kSql);
        if (PQresultStatus(res) == PGRES_TUPLES_OK) {
            const int n = PQntuples(res);
            for (int i = 0; i < n; ++i) {
                out.push_back(PgRowToRecord(res, i));
            }
        }
        PQclear(res);
        return out;
    }
#endif
#ifdef AUTOLOOP_WITH_SQLITE3
    if (db_ != nullptr) {
        const char* kSql =
            "SELECT episode_id, robot_id, policy_version, env_version, "
            "git_sha, seed, content_sha256, priority, admitted "
            "FROM episodes WHERE admitted = 1;";
        sqlite3_stmt* stmt = nullptr;
        if (sqlite3_prepare_v2(static_cast<sqlite3*>(db_), kSql, -1, &stmt,
                               nullptr) == SQLITE_OK) {
            while (sqlite3_step(stmt) == SQLITE_ROW) {
                out.push_back(RowToRecord(stmt));
            }
            sqlite3_finalize(stmt);
        }
        return out;
    }
#endif
    for (const auto& [_, r] : records_) {
        if (r.admitted) {
            out.push_back(r);
        }
    }
    return out;
}

std::vector<EpisodeMetaRecord> MetadataStore::QueryByPolicy(
    const std::string& policy_version) const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<EpisodeMetaRecord> out;
#ifdef AUTOLOOP_WITH_LIBPQ
    if (pg_ != nullptr) {
        const char* kSql =
            "SELECT episode_id, robot_id, policy_version, env_version, "
            "git_sha, seed, content_sha256, priority, admitted "
            "FROM episodes WHERE policy_version = $1;";
        const char* params[1] = {policy_version.c_str()};
        PGresult* res = PQexecParams(static_cast<PGconn*>(pg_), kSql, 1,
                                     nullptr, params, nullptr, nullptr, 0);
        if (PQresultStatus(res) == PGRES_TUPLES_OK) {
            const int n = PQntuples(res);
            for (int i = 0; i < n; ++i) {
                out.push_back(PgRowToRecord(res, i));
            }
        }
        PQclear(res);
        return out;
    }
#endif
#ifdef AUTOLOOP_WITH_SQLITE3
    if (db_ != nullptr) {
        const char* kSql =
            "SELECT episode_id, robot_id, policy_version, env_version, "
            "git_sha, seed, content_sha256, priority, admitted "
            "FROM episodes WHERE policy_version = ?;";
        sqlite3_stmt* stmt = nullptr;
        if (sqlite3_prepare_v2(static_cast<sqlite3*>(db_), kSql, -1, &stmt,
                               nullptr) == SQLITE_OK) {
            sqlite3_bind_text(stmt, 1, policy_version.c_str(), -1,
                              SQLITE_TRANSIENT);
            while (sqlite3_step(stmt) == SQLITE_ROW) {
                out.push_back(RowToRecord(stmt));
            }
            sqlite3_finalize(stmt);
        }
        return out;
    }
#endif
    for (const auto& [_, r] : records_) {
        if (r.policy_version == policy_version) {
            out.push_back(r);
        }
    }
    return out;
}

common::Status MetadataStore::Save() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (db_ != nullptr || pg_ != nullptr || store_path_.empty()) {
        return common::Status::OK();
    }
    const std::string dir = common::DirName(store_path_);
    if (!dir.empty() && !common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir metadata dir");
    }
    std::ostringstream oss;
    for (const auto& [_, r] : records_) {
        oss << common::JsonObject({
                   {"episode_id", r.episode_id},
                   {"robot_id", r.robot_id},
                   {"policy_version", r.policy_version},
                   {"env_version", r.env_version},
                   {"git_sha", r.git_sha},
                   {"seed", r.seed},
                   {"content_sha256", r.content_sha256},
                   {"priority", std::to_string(r.priority)},
                   {"admitted", r.admitted ? "true" : "false"},
               })
            << '\n';
    }
    const std::string tmp = store_path_ + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write metadata tmp");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, store_path_, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename metadata store");
    }
    return common::Status::OK();
}

size_t MetadataStore::size() const {
    std::lock_guard<std::mutex> lock(mu_);
#ifdef AUTOLOOP_WITH_LIBPQ
    if (pg_ != nullptr) {
        PGresult* res = PQexec(static_cast<PGconn*>(pg_),
                               "SELECT COUNT(*) FROM episodes;");
        size_t count = 0;
        if (PQresultStatus(res) == PGRES_TUPLES_OK && PQntuples(res) > 0) {
            count = static_cast<size_t>(std::atoll(PQgetvalue(res, 0, 0)));
        }
        PQclear(res);
        return count;
    }
#endif
#ifdef AUTOLOOP_WITH_SQLITE3
    if (db_ != nullptr) {
        sqlite3_stmt* stmt = nullptr;
        size_t count = 0;
        if (sqlite3_prepare_v2(static_cast<sqlite3*>(db_),
                               "SELECT COUNT(*) FROM episodes;", -1, &stmt,
                               nullptr) == SQLITE_OK) {
            if (sqlite3_step(stmt) == SQLITE_ROW) {
                count = static_cast<size_t>(sqlite3_column_int64(stmt, 0));
            }
            sqlite3_finalize(stmt);
        }
        return count;
    }
#endif
    return records_.size();
}

}  // namespace cloud
}  // namespace autoloop
