#pragma once
#include <cmath>
#include <exception>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
namespace testing { struct Case{const char*s,*n;void(*fn)();}; inline std::vector<Case>& cases(){static std::vector<Case> v;return v;} inline int failures=0; struct Reg{Reg(const char*s,const char*n,void(*f)()){cases().push_back({s,n,f});}}; struct Check{bool ok; Check(bool b,const char*e,int l):ok(b){if(!ok){++failures;std::cerr<<"FAIL "<<e<<" line "<<l<<" ";}} template<class T> Check& operator<<(const T&v){if(!ok)std::cerr<<v;return *this;} ~Check(){if(!ok)std::cerr<<'\n';}}; inline int RunAllTests(){for(auto&t:cases()){int before=failures;try{t.fn();}catch(const std::exception&e){++failures;std::cerr<<"EXCEPTION "<<t.s<<'.'<<t.n<<": "<<e.what()<<'\n';}catch(...){++failures;std::cerr<<"UNKNOWN EXCEPTION "<<t.s<<'.'<<t.n<<'\n';}std::cout<<(before==failures?"[ PASS ] ":"[ FAIL ] ")<<t.s<<'.'<<t.n<<'\n';}std::cout<<cases().size()<<" tests, "<<failures<<" failures\n";return failures?1:0;} }
#define TEST(S,N) static void S##_##N(); static testing::Reg reg_##S##_##N(#S,#N,&S##_##N); static void S##_##N()
#define EXPECT_TRUE(x) testing::Check(bool(x),"EXPECT_TRUE("#x")",__LINE__)
#define ASSERT_TRUE(x) EXPECT_TRUE(x)
#define EXPECT_FALSE(x) testing::Check(!bool(x),"EXPECT_FALSE("#x")",__LINE__)
#define ASSERT_FALSE(x) EXPECT_FALSE(x)
#define EXPECT_EQ(a,b) testing::Check(((a)==(b)),"EXPECT_EQ("#a","#b")",__LINE__)
#define ASSERT_EQ(a,b) EXPECT_EQ(a,b)
#define EXPECT_NE(a,b) testing::Check(((a)!=(b)),"EXPECT_NE("#a","#b")",__LINE__)
#define ASSERT_NE(a,b) EXPECT_NE(a,b)
#define EXPECT_GE(a,b) testing::Check(((a)>=(b)),"EXPECT_GE("#a","#b")",__LINE__)
#define EXPECT_LE(a,b) testing::Check(((a)<=(b)),"EXPECT_LE("#a","#b")",__LINE__)
#define EXPECT_NEAR(a,b,e) testing::Check((std::abs((a)-(b))<=(e)),"EXPECT_NEAR("#a","#b")",__LINE__)
