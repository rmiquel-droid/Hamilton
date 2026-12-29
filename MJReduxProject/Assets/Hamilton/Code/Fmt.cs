using System;

namespace Hamilton
{
    // Number and time formatting for the windows. Time uses the game's calendar (adapted from Alarmy's TimeText).
    internal static class Fmt
    {
        public static string Dist(double meters)
        {
            if (double.IsNaN(meters) || double.IsInfinity(meters)) return "-";
            double a = Math.Abs(meters);
            if (a < 10000) return $"{meters:N0} m";
            if (a < 1e9) return $"{meters / 1000:N1} km";
            return $"{meters / 1e9:N2} Gm";
        }

        public static string Speed(double ms) => double.IsNaN(ms) ? "-" : $"{ms:N1} m/s";

        // "1y 78d 01:08:39". Negative times get a leading minus.
        public static string Time(double seconds)
        {
            if (double.IsNaN(seconds) || double.IsInfinity(seconds)) return "-";
            var calendar = KSPUtil.dateTimeFormatter;
            long rest = (long)Math.Abs(seconds);
            long years = rest / (long)calendar.Year;
            rest %= (long)calendar.Year;
            long days = rest / (long)calendar.Day;
            rest %= (long)calendar.Day;
            long hours = rest / (long)calendar.Hour;
            rest %= (long)calendar.Hour;
            long minutes = rest / (long)calendar.Minute;
            long secs = rest % (long)calendar.Minute;

            string sign = seconds < 0 ? "-" : "";
            if (years > 0) return $"{sign}{years}y {days}d {hours:00}:{minutes:00}:{secs:00}";
            if (days > 0) return $"{sign}{days}d {hours:00}:{minutes:00}:{secs:00}";
            return $"{sign}{hours:00}:{minutes:00}:{secs:00}";
        }
    }
}
