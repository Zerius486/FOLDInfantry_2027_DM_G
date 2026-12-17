use strict;
use warnings;
my $path = shift @ARGV;
open my $in, '<:raw', $path or die "$path: $!";
local $/;
my $text = <$in>;
$text =~ s/\r\n/\n/g;
for my $name (@ARGV) {
    $text =~ /^((?:static\s+)?[A-Za-z_]\w*\s+\Q$name\E\([^;]*?\)\s*\{.*?^\})/ms
        or die "Cannot extract $name from $path";
    print "$1\n\n";
}
