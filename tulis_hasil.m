function tulis_hasil(fid, awalan, t, w, w_ref, target, p)
% Tulis besaran yang dibandingkan sebagai makro LaTeX.
j = find(w >= target, 1);
t95 = t(j-1) + (target - w(j-1))*(t(j) - t(j-1))/(w(j) - w(j-1));
we = w(end);
nama = {'Rpm', 'Tnf', 'Thrust', 'Torsi', 'Arus', 'Ek', 'Selisih'};
nilai = {angka_tex(we*60/(2*pi), '%.4f'), angka_tex(t95, '%.5f'), ...
         angka_tex(p.kT*we^2, '%.4f'), angka_tex(p.kQ*we^2, '%.5f'), ...
         angka_tex((p.V - p.Ke*we)/p.R, '%.4f'), ...
         angka_tex(0.5*p.I*we^2, '%.3f'), ...
         angka_tex(max(abs(w - w_ref)), '%.2e')};
for i = 1:numel(nama)
    fprintf(fid, '\\newcommand{\\%s%s}{%s}\n', awalan, nama{i}, nilai{i});
end
fprintf('%-4s: w(1 s) = %.6f rpm, t95 = %.6f s, selisih maks = %.3e rad/s\n', ...
        awalan, we*60/(2*pi), t95, max(abs(w - w_ref)));
end
