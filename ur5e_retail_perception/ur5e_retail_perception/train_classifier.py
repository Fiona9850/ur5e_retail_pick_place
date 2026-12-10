"""Train the item classifier (Random Forest on colour-histogram + 3D-size features).

    ros2 run ur5e_retail_perception train_classifier data1.npz [data2.npz ...] --out model.joblib
"""
import argparse
import os

import joblib
import numpy as np
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import classification_report, confusion_matrix
from sklearn.model_selection import train_test_split


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('data', nargs='+')
    ap.add_argument('--out', required=True)
    args = ap.parse_args()

    X = np.concatenate([np.load(f)['X'] for f in args.data])
    y = np.concatenate([np.load(f)['y'] for f in args.data])
    names = list(np.load(args.data[0])['feature_names'])
    print(f'{len(y)} samples, classes: { {c: int((y == c).sum()) for c in np.unique(y)} }')

    Xtr, Xte, ytr, yte = train_test_split(X, y, test_size=0.25, stratify=y, random_state=0)
    clf = RandomForestClassifier(n_estimators=200, random_state=0)
    clf.fit(Xtr, ytr)
    pred = clf.predict(Xte)
    acc = float((pred == yte).mean())
    labels = list(clf.classes_)
    report = (f'test accuracy: {acc * 100:.1f}% on {len(yte)} held-out samples\n\n'
              f'{classification_report(yte, pred, labels=labels)}\n'
              f'confusion matrix (rows = true, cols = predicted, order {labels}):\n'
              f'{confusion_matrix(yte, pred, labels=labels)}\n')
    imp = sorted(zip(clf.feature_importances_, names), reverse=True)[:8]
    report += '\nmost important features:\n' + '\n'.join(f'  {n:16s} {v:.3f}' for v, n in imp) + '\n'
    print(report)

    clf.fit(X, y)  # final model on all data
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    joblib.dump({'model': clf, 'classes': list(clf.classes_), 'feature_names': names}, args.out)
    with open(os.path.splitext(args.out)[0] + '_metrics.txt', 'w') as f:
        f.write(report)
    print('saved', args.out)


if __name__ == '__main__':
    main()
