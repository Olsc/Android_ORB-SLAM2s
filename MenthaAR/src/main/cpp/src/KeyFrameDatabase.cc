/**
* This file is part of ORB-SLAM2.
*
* Copyright (C) 2014-2016 Raúl Mur-Artal <raulmur at unizar dot es> (University of Zaragoza)
* For more information see <https://github.com/raulmur/ORB_SLAM2>
*
* ORB-SLAM2 is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM2 is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with ORB-SLAM2. If not, see <http://www.gnu.org/licenses/>.
*/

/*
 * This project is based on ORB-SLAM2.
 *
 * The ORB-SLAM2 project was ported to the Android platform by Ads
 * under the GitHub account Martin20150405 in 2017.
 *
 * Starting from August 25, 2025, Olsc began modifying this project.
 * On the basis of the original project, functions such as map saving,
 * map loading, and relocalization were added.
 *
 * This project is distributed under the GNU General Public License
 * version 3, together with ORB-SLAM2.
 */

#include "Config.h"
#include "KeyFrame.h"
#include "KeyFrameDatabase.h"
#include <mutex>

using namespace std;

namespace ORB_SLAM2
{

KeyFrameDatabase::~KeyFrameDatabase()
{
    delete mpTree;
}

KeyFrameDatabase::KeyFrameDatabase ():
    mpTree(new HBSTTree()), mnErasedCount(0)
{
}

void KeyFrameDatabase::add(KeyFrame *pKF)
{
    unique_lock<mutex> lock(mMutex);

    // 描述子为空或行数不足时跳过，保证下标不越界
    if (pKF->mDescriptors.empty() || pKF->N <= 0 || pKF->N > pKF->mDescriptors.rows) return;

    std::vector<size_t> objects(pKF->N);
    for(int i=0; i<pKF->N; i++) objects[i] = i;

    HBSTTree::MatchableVector matchables = HBSTTree::getMatchables(pKF->mDescriptors, objects, pKF->mnId);
    mpTree->add(matchables);

    mhmKeyFrames[pKF->mnId] = pKF;
}

void KeyFrameDatabase::erase(KeyFrame* pKF)
{
    {
        unique_lock<mutex> lock(mMutex);
        if (mhmKeyFrames.erase(pKF->mnId) > 0) {
            mnErasedCount++;
            if (mnErasedCount >= KFD_REBUILD_ERASE_TH) {
                mnErasedCount = 0;
                mbRebuildPending.store(true, std::memory_order_release);
            }
        }
    }
}

void KeyFrameDatabase::RebuildIfPending()
{
    if (mbRebuildPending.load(std::memory_order_acquire)) {
        if (mbRebuildPending.exchange(false, std::memory_order_acq_rel)) {
            rebuild();
        }
    }
}

void KeyFrameDatabase::clear()
{
    unique_lock<mutex> lock(mMutex);
    mpTree->clear();
    mhmKeyFrames.clear();
    mnErasedCount = 0;
    ++mnClearGeneration;
    mbRebuildPending.store(false, std::memory_order_release); // 清空后无需重建
}

vector<KeyFrame*> KeyFrameDatabase::DetectLoopCandidates(KeyFrame* pKF, float minScore)
{
    KeyFrameSet spConnectedKeyFrames = pKF->GetConnectedKeyFrames();
    list<pair<float,KeyFrame*> > lScoreAndMatch;

    {
        if (pKF->mDescriptors.empty()) return vector<KeyFrame*>();

        // 使用瞬时 query matchables，而非 pKF->GetHBSTTree()；本函数对每个关键帧都会调用一次。
        std::vector<size_t> objects(pKF->N);
        for(int i=0; i<pKF->N; i++) objects[i] = i;

        HBSTTree::MatchableVector query_matchables = HBSTTree::getMatchables(pKF->mDescriptors, objects, pKF->mnId);

        // 只需要每个关键帧的匹配数，用计数遍历代替构造匹配向量（按 id 升序，顺序与内存地址无关）
        std::vector<std::pair<uint64_t, uint32_t>> matchCounts;
        unique_lock<mutex> lock(mMutex);
        mpTree->matchCount(query_matchables, matchCounts, KFD_HBST_MATCH_LIMIT);

        for (const auto& match_pair : matchCounts) {
            long unsigned int id = match_pair.first;
            if (id == pKF->mnId) continue;

            auto itKF = mhmKeyFrames.find(id);
            if (itKF == mhmKeyFrames.end()) continue;

            KeyFrame* pKFi = itKF->second;
            if (spConnectedKeyFrames.count(pKFi)) continue;
            if (pKFi->GetMap() != pKF->GetMap()) continue;

            int num_matches = (int)match_pair.second;
            float score = (float)num_matches / (float)pKF->N;

            pKFi->mLoopScore = score;
            pKFi->mnLoopQuery = pKF->mnId;

            if (num_matches >= KFD_LOOP_MIN_WORD_MATCHES) {
                lScoreAndMatch.push_back(make_pair(score, pKFi));
            }
        }
        lock.unlock();
        for (auto m : query_matchables) delete m;
    }

    if(lScoreAndMatch.empty())
        return vector<KeyFrame*>();

    list<pair<float,KeyFrame*> > lAccScoreAndMatch;
    float bestAccScore = 0;

    for(list<pair<float,KeyFrame*> >::iterator it=lScoreAndMatch.begin(), itend=lScoreAndMatch.end(); it!=itend; it++)
    {
        KeyFrame* pKFi = it->second;
        vector<KeyFrame*> vpNeighs = pKFi->GetBestCovisibilityKeyFrames(COVISIBILITY_NEIGHBOR_COUNT);

        float bestScore = it->first;
        float accScore = it->first;
        KeyFrame* pBestKF = pKFi;
        for(vector<KeyFrame*>::iterator vit=vpNeighs.begin(), vend=vpNeighs.end(); vit!=vend; vit++)
        {
            KeyFrame* pKF2 = *vit;
            if (pKF2->mnLoopQuery == pKF->mnId && pKF2->mLoopScore > 0)
            {
                accScore+=pKF2->mLoopScore;
                if(pKF2->mLoopScore>bestScore)
                {
                    pBestKF=pKF2;
                    bestScore = pKF2->mLoopScore;
                }
            }
        }

        lAccScoreAndMatch.push_back(make_pair(accScore,pBestKF));
        if(accScore>bestAccScore)
            bestAccScore=accScore;
    }

    float minScoreToRetain = KFD_SCORE_RETAIN_RATIO*bestAccScore;

    KeyFrameSet spAlreadyAddedKF;
    vector<KeyFrame*> vpLoopCandidates;
    vpLoopCandidates.reserve(lAccScoreAndMatch.size());

    for(list<pair<float,KeyFrame*> >::iterator it=lAccScoreAndMatch.begin(), itend=lAccScoreAndMatch.end(); it!=itend; it++)
    {
        if(it->first>minScoreToRetain)
        {
            KeyFrame* pKFi = it->second;
            if(!spAlreadyAddedKF.count(pKFi))
            {
                vpLoopCandidates.push_back(pKFi);
                spAlreadyAddedKF.insert(pKFi);
            }
        }
    }

    return vpLoopCandidates;
}

vector<KeyFrame*> KeyFrameDatabase::DetectRelocalizationCandidates(Frame *F)
{
    list<pair<float,KeyFrame*> > lScoreAndMatch;

    {
        if (F->mDescriptors.empty()) return vector<KeyFrame*>();

        // 复用帧自身缓存的 HBST 树（重定位路径上已由 SearchByHBST 构建）；matchables 归树所有，调用方不得 delete
        std::shared_ptr<HBSTTree> treeQuery = F->GetHBSTTree();
        if (!treeQuery) return vector<KeyFrame*>();

        std::vector<std::pair<uint64_t, uint32_t>> matchCounts;
        unique_lock<mutex> lock(mMutex);
        mpTree->matchCount(treeQuery->matchables(), matchCounts, KFD_HBST_MATCH_LIMIT);

        for (const auto& match_pair : matchCounts) {
            long unsigned int id = match_pair.first;
            auto itKF = mhmKeyFrames.find(id);
            if (itKF == mhmKeyFrames.end()) continue;

            KeyFrame* pKFi = itKF->second;

            int num_matches = (int)match_pair.second;
            float score = (float)num_matches / (float)F->N;

            pKFi->mRelocScore = score;
            pKFi->mnRelocQuery = F->mnId;

            if (num_matches > KFD_RELOC_MIN_WORD_MATCHES) {
                lScoreAndMatch.push_back(make_pair(score, pKFi));
            }
        }
    }

    if(lScoreAndMatch.empty())
        return vector<KeyFrame*>();

    list<pair<float,KeyFrame*> > lAccScoreAndMatch;
    float bestAccScore = 0;

    for(list<pair<float,KeyFrame*> >::iterator it=lScoreAndMatch.begin(), itend=lScoreAndMatch.end(); it!=itend; it++)
    {
        KeyFrame* pKFi = it->second;
        vector<KeyFrame*> vpNeighs = pKFi->GetBestCovisibilityKeyFrames(COVISIBILITY_NEIGHBOR_COUNT);

        float bestScore = it->first;
        float accScore = bestScore;
        KeyFrame* pBestKF = pKFi;
        for(vector<KeyFrame*>::iterator vit=vpNeighs.begin(), vend=vpNeighs.end(); vit!=vend; vit++)
        {
            KeyFrame* pKF2 = *vit;
            if (pKF2->mnRelocQuery == F->mnId && pKF2->mRelocScore > 0)
            {
                accScore+=pKF2->mRelocScore;
                if(pKF2->mRelocScore>bestScore)
                {
                    pBestKF=pKF2;
                    bestScore = pKF2->mRelocScore;
                }
            }
        }
        lAccScoreAndMatch.push_back(make_pair(accScore,pBestKF));
        if(accScore>bestAccScore)
            bestAccScore=accScore;
    }

    float minScoreToRetain = KFD_SCORE_RETAIN_RATIO*bestAccScore;
    KeyFrameSet spAlreadyAddedKF;
    vector<KeyFrame*> vpRelocCandidates;
    vpRelocCandidates.reserve(lAccScoreAndMatch.size());
    for(list<pair<float,KeyFrame*> >::iterator it=lAccScoreAndMatch.begin(), itend=lAccScoreAndMatch.end(); it!=itend; it++)
    {
        if(it->first>minScoreToRetain)
        {
            KeyFrame* pKFi = it->second;
            if(!spAlreadyAddedKF.count(pKFi))
            {
                vpRelocCandidates.push_back(pKFi);
                spAlreadyAddedKF.insert(pKFi);
            }
        }
    }

    if(vpRelocCandidates.size() > RELOC_MAX_CANDIDATES)
    {
        vpRelocCandidates.resize(RELOC_MAX_CANDIDATES);
    }

    return vpRelocCandidates;
}

void KeyFrameDatabase::rebuild()
{
    // 1. 在锁内获取当前活动关键帧快照
    std::vector<KeyFrame*> vpKFs;
    unsigned long generation = 0;
    {
        unique_lock<mutex> lock(mMutex);
        generation = mnClearGeneration;
        vpKFs.reserve(mhmKeyFrames.size());
        for (auto& pair : mhmKeyFrames) {
            if (pair.second && !pair.second->isBad())
                vpKFs.push_back(pair.second);
        }
    }

    // 2. 在锁外无锁构建新树
    HBSTTree* pNewTree = new HBSTTree();
    for (KeyFrame* pKF : vpKFs) {
        if (!pKF || pKF->isBad() || pKF->mDescriptors.empty()) continue;
        if (pKF->N <= 0 || pKF->N > pKF->mDescriptors.rows) continue;

        std::vector<size_t> objects(pKF->N);
        for(int i = 0; i < pKF->N; i++) objects[i] = i;

        HBSTTree::MatchableVector matchables = HBSTTree::getMatchables(pKF->mDescriptors, objects, pKF->mnId);
        pNewTree->add(matchables);
    }

    // 3. 仅在替换树指针的瞬间持锁，旧树在锁外释放；期间库已被清空时新树作废
    HBSTTree* pOldTree = nullptr;
    {
        unique_lock<mutex> lock(mMutex);
        if (generation != mnClearGeneration)
        {
            pOldTree = pNewTree;
        }
        else
        {
            pOldTree = mpTree;
            mpTree = pNewTree;
        }
    }

    delete pOldTree;
}

} // namespace ORB_SLAM2
