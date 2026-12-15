function s = angka_tex(x, fmt)
% Format angka untuk LaTeX: koma desimal dan pangkat sepuluh.
s = sprintf(fmt, x);
p = strfind(s, 'e');
if isempty(p)
    s = strrep(s, '.', '{,}');
else
    mantisa = strrep(s(1:p(1)-1), '.', '{,}');
    pangkat = str2double(s(p(1)+1:end));
    s = sprintf('\\ensuremath{%s\\times10^{%d}}', mantisa, pangkat);
end
end
