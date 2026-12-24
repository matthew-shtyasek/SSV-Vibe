// Common to the test programs (rms_math_tests.cpp, harness/harness_tests.cpp): the counters, the macros CHECK and the runner of the registry of tests.
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

inline bool g_verbose = false;
inline int g_checks = 0;
inline int g_failed = 0;
inline const char* g_root = NULL;// root folder of the repository (the configuration files that some tests read)

// Keep the runtime assertion for constant as well as variable conditions (MSVC C4127).
inline void ReportCheck( bool failed, const char* file, int line, const char* expression )
{
	if (failed)
	{
		g_failed++;
		printf( "FAILED %s:%d: %s\n", file, line, expression );
	}
}

#define CHECK( cond ) do { g_checks++; ReportCheck( !(cond), __FILE__, __LINE__, #cond ); } while (0)
#define CHECK_NEAR( a, b, tol ) do { g_checks++; if (!(fabs( (a) - (b) ) <= (tol))) { g_failed++; printf( "FAILED %s:%d: %s = %.9f, %s = %.9f (tolerance %g)\n", __FILE__, __LINE__, #a, (double)(a), #b, (double)(b), (double)(tol) ); } } while (0)

// the tests, in the order in which they run; each starts with the same seed of rand(), so that it does not depend on the others (or on a filter)
struct TestCase
{
	const char* name;
	void (*run)( void );
};

inline constexpr unsigned TEST_SEED = 12345;

/**
 * Runs the tests. Usage of the program: <program> [root of the repository] [--filter <text>] [--exact <name>] [--list]
 *  --filter: only the tests whose name contains the text; --list: the names of the tests. RCS_VERBOSE=1 in the environment prints the details.
 * A test that checks nothing fails. Returns the exit code of the program.
 */
inline int RunTests( int argc, char** argv, const TestCase* tests, size_t count )
{
	g_verbose = (getenv( "RCS_VERBOSE" ) != NULL);
	const bool progress = (getenv( "SSV_TEST_PROGRESS" ) != NULL);
	const char* filter = NULL;
	bool list = false;
	bool exact = false;
	for (int i = 1; i < argc; i++)
	{
		if ((strcmp( argv[i], "--filter" ) == 0) && ((i + 1) < argc)) filter = argv[++i];
		else if ((strcmp( argv[i], "--exact" ) == 0) && ((i + 1) < argc)) { filter = argv[++i]; exact = true; }
		else if (strcmp( argv[i], "--list" ) == 0) list = true;
		else g_root = argv[i];
	}

	int run = 0;
	std::vector<std::string> failedTests;
	for (size_t t = 0; t < count; t++)
	{
		const TestCase& tc = tests[t];
		if ((filter != NULL) && (exact ? (strcmp( tc.name, filter ) != 0) : (strstr( tc.name, filter ) == NULL))) continue;
		if (list)
		{
			printf( "%s\n", tc.name );
			continue;
		}
		srand( TEST_SEED );
		if (progress) { printf( "START %s\n", tc.name ); fflush( stdout ); }
		const int checks = g_checks, failed = g_failed;
		const clock_t t0 = clock();
		tc.run();
		run++;
		if (g_verbose || progress) printf( "test %s: %d checks, %.2f s\n", tc.name, g_checks - checks, (double)(clock() - t0) / CLOCKS_PER_SEC );
		if (progress) fflush( stdout );
		if (g_checks == checks)
		{
			// a test that checks nothing does not test anything
			g_failed++;
			printf( "FAILED test %s: no checks\n", tc.name );
		}
		if (g_failed != failed) failedTests.push_back( tc.name );
	}
	if (list) return 0;
	if (run == 0)
	{
		printf( "no test matches the filter \"%s\"\n", (filter != NULL) ? filter : "" );
		return 1;
	}
	for (const std::string& n : failedTests) printf( "failed test: %s\n", n.c_str() );
	printf( "%d tests, %d checks, %d failed\n", run, g_checks, g_failed );
	return (g_failed == 0) ? 0 : 1;
}
