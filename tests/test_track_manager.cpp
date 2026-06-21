#include "TrackManager.hpp"

#include <gtest/gtest.h>

using namespace fusioncore::fusion;

TEST(TrackManager, CreateTrackIsTentative) {
    TrackManager mgr;
    auto& t = mgr.create_track(0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1000);
    EXPECT_EQ(t.state, TrackState::TENTATIVE);
    EXPECT_EQ(t.hit_count, 1u);
    EXPECT_EQ(mgr.active_track_count(), 1u);
}

TEST(TrackManager, ConfirmAfterHits) {
    TrackManager::Config cfg;
    cfg.confirm_hits = 3;
    TrackManager mgr(cfg);

    auto& t = mgr.create_track(0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1000);
    uint32_t id = t.id;

    // Already has 1 hit from creation
    mgr.record_hit(id);  // 2
    mgr.update_lifecycle();
    EXPECT_EQ(mgr.tracks()[0].state, TrackState::TENTATIVE);

    mgr.record_hit(id);  // 3
    mgr.update_lifecycle();
    EXPECT_EQ(mgr.tracks()[0].state, TrackState::CONFIRMED);
}

TEST(TrackManager, CoastAndRecover) {
    TrackManager::Config cfg;
    cfg.confirm_hits = 1;
    TrackManager mgr(cfg);

    auto& t = mgr.create_track(0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1000);
    uint32_t id = t.id;
    mgr.update_lifecycle();  // confirm (1 hit >= 1)
    EXPECT_EQ(mgr.tracks()[0].state, TrackState::CONFIRMED);

    mgr.record_miss(id);
    mgr.update_lifecycle();
    EXPECT_EQ(mgr.tracks()[0].state, TrackState::COASTING);

    mgr.record_hit(id);
    mgr.update_lifecycle();
    EXPECT_EQ(mgr.tracks()[0].state, TrackState::CONFIRMED);
}

TEST(TrackManager, DeleteAfterMisses) {
    TrackManager::Config cfg;
    cfg.confirm_hits = 1;
    cfg.delete_misses = 3;
    TrackManager mgr(cfg);

    auto& t = mgr.create_track(0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1000);
    uint32_t id = t.id;

    mgr.record_miss(id);  // 1
    mgr.update_lifecycle();
    EXPECT_EQ(mgr.active_track_count(), 1u);

    mgr.record_miss(id);  // 2
    mgr.update_lifecycle();
    EXPECT_EQ(mgr.active_track_count(), 1u);

    mgr.record_miss(id);  // 3
    mgr.update_lifecycle();
    EXPECT_EQ(mgr.active_track_count(), 0u);
}

TEST(TrackManager, PredictAllMovesTracks) {
    TrackManager mgr;
    mgr.create_track(0.0, 0.0, 10.0, 5.0, 1.0, 1.0, 0);

    // Predict to 1 second later (1e9 ns)
    mgr.predict_all(1'000'000'000, 0.0);  // zero process noise for exact test

    EXPECT_NEAR(mgr.tracks()[0].filter.x(), 10.0, 1e-6);
    EXPECT_NEAR(mgr.tracks()[0].filter.y(), 5.0, 1e-6);
}

TEST(TrackManager, MultipleTracksIndependent) {
    TrackManager mgr;
    mgr.create_track(0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1000);
    mgr.create_track(50.0, 50.0, 0.0, 0.0, 1.0, 1.0, 1000);
    EXPECT_EQ(mgr.active_track_count(), 2u);

    // IDs should be unique
    EXPECT_NE(mgr.tracks()[0].id, mgr.tracks()[1].id);
}
