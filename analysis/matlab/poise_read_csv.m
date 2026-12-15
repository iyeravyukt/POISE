function data = poise_read_csv(path)
%POISE_READ_CSV Read a POISE test CSV into a struct of column vectors.
%   data = POISE_READ_CSV(path) reads a comma-separated file whose first
%   non-comment line is a header row. Lines starting with '#' before the
%   header are kept as metadata in data.meta_ (cell array of strings).
%   Each header becomes a field name, e.g. torque_nm -> data.torque_nm.
%
%   Works in MATLAB and GNU Octave (no readtable needed).

fid = fopen(path, 'r');
if fid < 0
    error('poise:io', 'Cannot open %s', path);
end
cleaner = onCleanup(@() fclose(fid));

meta = {};
line = fgetl(fid);
while ischar(line) && (isempty(strtrim(line)) || strncmp(strtrim(line), '#', 1))
    if ~isempty(strtrim(line))
        meta{end+1} = strtrim(line(2:end)); %#ok<AGROW>
    end
    line = fgetl(fid);
end
if ~ischar(line)
    error('poise:format', '%s has no header row', path);
end

names = strtrim(strsplit(line, ','));
fmt = repmat('%f', 1, numel(names));
cols = textscan(fid, fmt, 'Delimiter', ',', 'CollectOutput', true);
values = cols{1};

data = struct();
for k = 1:numel(names)
    name = matlab.lang.makeValidName(names{k});
    data.(name) = values(:, k);
end
data.meta_ = meta;
end
