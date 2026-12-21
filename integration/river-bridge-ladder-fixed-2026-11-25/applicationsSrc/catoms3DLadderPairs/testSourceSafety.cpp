#include "sourceSafety.h"
#include <cassert>
#include <cmath>
#include <iostream>

int main(){
    using Poses=std::map<unsigned,int>;
    const auto adjacent=[](int a,int b){return std::abs(a-b)==1;};
    Poses line{{1,1},{2,2},{3,3},{4,4},{5,5},{6,6}};
    std::set<unsigned> supply{1,2,3,4,5,6};
    auto end=SourceSafety::remainder(line,supply,1u,2u,adjacent);
    assert((end==std::vector<unsigned>{3,4,5,6}));
    assert(SourceSafety::connected(line,end,adjacent));
    auto middle=SourceSafety::remainder(line,supply,3u,4u,adjacent);
    assert((middle==std::vector<unsigned>{1,2,5,6}));
    assert(!SourceSafety::connected(line,middle,adjacent));
    assert(SourceSafety::connected(line,std::vector<unsigned>{},adjacent));
    assert(SourceSafety::connected(line,std::vector<unsigned>{1},adjacent));
    assert(!SourceSafety::connected(line,std::vector<unsigned>{1,99},adjacent));
    assert(!SourceSafety::connected(line,std::vector<unsigned>{1,1},adjacent));
    line.emplace(7,20);line.emplace(8,21);supply.insert(7);supply.insert(8);
    auto other=SourceSafety::remainder(line,supply,7u,8u,adjacent);
    assert(other.empty()); // Deliberately separate supply pools are independent.
    assert(SourceSafety::connected(line,end,adjacent));
    line[1]=19;line[2]=18; // Pair now adjoins another deployed target group.
    assert(SourceSafety::connected(line,end,adjacent)); // Recorded source unchanged.
    line[4]=30;
    assert(!SourceSafety::connected(line,end,adjacent)); // Grounded fragments still reject.
    using Plane=std::map<unsigned,std::pair<int,int>>;
    Plane ladder{{1,{0,0}},{2,{0,1}},{3,{1,0}},{4,{1,1}},{5,{2,0}},{6,{2,1}}};
    const auto planar=[](const auto&a,const auto&b){return std::abs(a.first-b.first)+std::abs(a.second-b.second)==1;};
    assert(SourceSafety::connected(ladder,std::vector<unsigned>{1,2,4,5,6},planar));
    assert(SourceSafety::connected(ladder,std::vector<unsigned>{1,2,3,5,6},planar));
    auto joint=SourceSafety::remainder(ladder,std::set<unsigned>{1,2,3,4,5,6},3u,4u,planar);
    assert(!SourceSafety::connected(ladder,joint,planar)); // Neither member alone is a cut; the adjacent pair is.
    std::cout<<"PASS source safety: end departure, middle split, independent pools, explicit membership, invalid IDs and changed source\n";
}
