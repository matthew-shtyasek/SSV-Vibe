#ifndef _STEP_PROFILER_H_
#define _STEP_PROFILER_H_

#include <algorithm>
#include <array>
#include <chrono>
#include <map>
#include <string>
#include <string_view>
#include <vector>

// Optional, bounded wall-clock timing. It does not change the simulation timestep.
class StepProfiler
{
	public:
		static constexpr size_t WINDOW = 512;
		static constexpr double PEAK_MS = 8.0;
		struct Record
		{
			std::string name, phase;
			double simt, p50, p95, p99, maximum;
			size_t count;
			bool peak;
		};

	private:
		struct Samples
		{
			std::array<double, WINDOW> ms{};
			size_t count = 0;
		};
		std::map<std::pair<std::string, std::string>, Samples> data;
		std::vector<Record> records;
		std::chrono::steady_clock::time_point previousFrame{};

	public:
		double BeginFrame()
		{
			const auto now = std::chrono::steady_clock::now();
			const double interval = previousFrame == std::chrono::steady_clock::time_point{} ? 0.0 :
				std::chrono::duration<double, std::milli>( now - previousFrame ).count();
			previousFrame = now;
			return interval;
		}

		void ResetFrame() { previousFrame = {}; }

		void Observe( std::string_view name, std::string_view phase, double simt, double ms )
		{
			const std::pair<std::string, std::string> key{std::string( name ), std::string( phase )};
			auto& sample = data[key];
			sample.ms[sample.count++] = ms;
			if (ms >= PEAK_MS) records.push_back( {key.first, key.second, simt, 0.0, 0.0, 0.0, ms, 1, true} );
			if (sample.count == WINDOW)
			{
				std::sort( sample.ms.begin(), sample.ms.end() );
				const auto percentile = [&]( size_t percent ) { return sample.ms[(WINDOW * percent + 99) / 100 - 1]; };
				records.push_back( {key.first, key.second, simt, percentile( 50 ), percentile( 95 ), percentile( 99 ), sample.ms.back(), WINDOW, false} );
				sample.count = 0;
			}
		}

		std::vector<Record> TakeRecords()
		{
			std::vector<Record> result;
			result.swap( records );
			return result;
		}

		class Scope
		{
			StepProfiler* profile;
			std::string_view name, phase;
			double simt;
			std::chrono::steady_clock::time_point start;

		public:
			Scope( StepProfiler* profile, std::string_view name, std::string_view phase, double simt )
				: profile( profile ), name( name ), phase( phase ), simt( simt )
			{
				if (profile) start = std::chrono::steady_clock::now();
			}
			Scope( const Scope& ) = delete;
			Scope& operator=( const Scope& ) = delete;
			~Scope() { Finish(); }
			void Finish()
			{
				if (!profile) return;
				const double ms = std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - start ).count();
				profile->Observe( name, phase, simt, ms );
				profile = nullptr;
			}
		};
};

#endif
