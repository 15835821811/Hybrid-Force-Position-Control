"""Fixed typed numeric chunks with a checksum-committed index."""

import os
from pathlib import Path

import numpy as np

from .book import load, sha, write


class Journal:
    def __init__(self, directory, chunk_size=256):
        self.path=Path(directory)
        self.path.mkdir(parents=True,exist_ok=False)
        self.chunk_size=chunk_size
        self.rows=[]
        self.schema=None
        self.blocks=[]
        self.count=0
        self.last_time=None
        self.write_index()

    def write_index(self):
        temporary=self.path/"index.pending.json"
        write(temporary,dict(format="full_chain_numeric_v1",schema=self.schema,blocks=self.blocks,rows=self.count))
        os.replace(temporary,self.path/"index.json")

    def append(self, record):
        row={key:np.array(value,copy=True) for key,value in record.items()}
        if any(value.dtype.kind not in "bifu" for value in row.values()):
            raise TypeError("physical records require numeric arrays")
        schema={key:[value.dtype.str,list(value.shape)] for key,value in row.items()}
        if self.schema is None:
            self.schema=schema
        if schema!=self.schema:
            raise ValueError("physical record schema changed")
        t=float(row["time_s"])
        if not np.isfinite(t) or self.last_time is not None and t<=self.last_time:
            raise ValueError("invalid physical record time")
        self.last_time=t
        self.rows.append(row)
        if len(self.rows)>=self.chunk_size:
            self.commit()

    def commit(self):
        if not self.rows:
            return
        path=self.path/f"block_{len(self.blocks):05d}.npz"
        temporary=path.with_suffix(".tmp")
        data={key:np.stack([row[key] for row in self.rows]) for key in self.schema}
        with temporary.open("xb") as f:
            np.savez_compressed(f,**data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temporary,path)
        self.blocks.append(dict(file=path.name,sha256=sha(path),first=self.count,length=len(self.rows)))
        self.count+=len(self.rows)
        self.write_index()
        self.rows.clear()

    def close(self):
        self.commit()
        return read(self.path)


def read(directory):
    path=Path(directory)
    index=load(path/"index.json")
    assert index["format"]=="full_chain_numeric_v1"
    values={key:[] for key in index["schema"] or {}}
    count=0
    for block in index["blocks"]:
        file=path/block["file"]
        if sha(file)!=block["sha256"] or count!=block["first"]:
            raise ValueError("committed physical record mismatch")
        with np.load(file,allow_pickle=False) as z:
            if set(z.files)!=set(values):
                raise ValueError("committed physical record schema mismatch")
            for key, (dtype,shape) in index["schema"].items():
                value=z[key]
                if value.dtype.str!=dtype or list(value.shape)!=[block["length"],*shape]:
                    raise ValueError(f"committed physical record shape or dtype mismatch: {key}")
                values[key].append(value)
        count+=block["length"]
    if count!=index["rows"]:
        raise ValueError("committed physical record count mismatch")
    result={key:np.concatenate(blocks) for key,blocks in values.items()}
    if count and (not np.all(np.isfinite(result["time_s"])) or np.any(np.diff(result["time_s"])<=0)):
        raise ValueError("committed physical times out of order")
    return result
